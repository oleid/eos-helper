//! Component wiring from the configuration (design.md sections 2
//! and 9): config in, running components out.
//!
//! The build creates one Modbus RTU connection and shares it between
//! the meter source (reads) and the control side (writes): the
//! adapter serialises access through its internal lock, so both ends
//! see the same bus.

use std::sync::Arc;
use std::time::Duration;

use anyhow::Context;

use device_lib::{DeviceConfig, ModbusDevice, ModbusRtuAdapter, RegisterInterface};

use crate::config::Config;
use crate::control::soc_managed::SocManagedInverter;
use crate::eos::measurement::EosMeasurementPusher;
use crate::modbus::counter::CounterRegisters;
use crate::plan::eos::EosPlanSource;
use crate::plan::guard::GuardConfig;
use crate::runtime::clock::{Clock, Sleeper, SystemClock, SystemSleeper};
use crate::runtime::control_loop::{
    ControlLoop, LoopSettings, ShutdownSignal, SystemShutdown, TelemetryPublisher,
};
use crate::runtime::status::StatusShare;
use crate::telemetry::mqtt::{
    broker_address, Identity, MqttTelemetry, QueuedPublisher, RumqttPublisher,
};

/// The shared Modbus interface: the meter source and the control
/// side each hold one `ModbusDevice`, both over the same RTU bus.
/// device-lib serialises the bus through the adapter's internal
/// lock, so two ends cannot interleave frames.
#[derive(Clone)]
struct SharedInterface(Arc<dyn RegisterInterface>);

#[async_trait::async_trait]
impl RegisterInterface for SharedInterface {
    async fn read_registers(
        &self,
        address: u16,
        count: u16,
    ) -> Result<Vec<u16>, device_lib::Error> {
        self.0.read_registers(address, count).await
    }

    async fn read_input_registers(
        &self,
        address: u16,
        count: u16,
    ) -> Result<Vec<u16>, device_lib::Error> {
        self.0.read_input_registers(address, count).await
    }

    async fn read_coils(&self, address: u16, count: u16) -> Result<Vec<bool>, device_lib::Error> {
        self.0.read_coils(address, count).await
    }

    async fn read_discrete_inputs(
        &self,
        address: u16,
        count: u16,
    ) -> Result<Vec<bool>, device_lib::Error> {
        self.0.read_discrete_inputs(address, count).await
    }

    async fn write_register(&self, address: u16, value: u16) -> Result<(), device_lib::Error> {
        self.0.write_register(address, value).await
    }

    async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), device_lib::Error> {
        self.0.write_registers(address, values).await
    }

    async fn write_coil(&self, address: u16, value: bool) -> Result<(), device_lib::Error> {
        self.0.write_coil(address, value).await
    }
}

/// The built agent: the control loop and the status surface for MQTT.
pub struct BuiltAgent {
    /// The control loop to run.
    pub control_loop: ControlLoop,
    /// The shared status surface for the telemetry.
    pub status: Arc<StatusShare>,
}

/// Builds all components from the configuration. Fails when a
/// required input is missing: the device definition or the serial
/// port.
pub async fn build(config: &Config) -> anyhow::Result<BuiltAgent> {
    // One Modbus RTU connection, shared by the meter source and the
    // control side (see SharedInterface).
    let definition_text = std::fs::read_to_string(&config.inverter.device_definition_path)
        .with_context(|| {
            format!(
                "cannot read the device definition '{}'",
                config.inverter.device_definition_path.display()
            )
        })?;
    let definition: DeviceConfig = toml::from_str(&definition_text).with_context(|| {
        format!(
            "the device definition '{}' has invalid syntax",
            config.inverter.device_definition_path.display()
        )
    })?;
    let sensors = definition
        .resolve()
        .context("the device definition is not valid")?;

    let adapter = ModbusRtuAdapter::new(
        &config.inverter.tty,
        config.inverter.modbus_baud,
        config.inverter.modbus_slave_id,
    )
    .await
    .with_context(|| {
        format!(
            "cannot open the inverter serial port '{}'",
            config.inverter.tty
        )
    })?;
    let bus: Arc<dyn RegisterInterface> = Arc::new(adapter);

    let meter_device =
        ModbusDevice::new(Box::new(SharedInterface(Arc::clone(&bus))), sensors.clone());
    let control_device = ModbusDevice::new(Box::new(SharedInterface(bus)), sensors);

    let meter = CounterRegisters::new(meter_device, &config.meter);
    let device_control =
        SocManagedInverter::new(control_device, Box::new(meter), &config.inverter)?;

    let push = Arc::new(EosMeasurementPusher::new(&config.eos.base_url, &config.eos))
        as Arc<dyn crate::runtime::control_loop::MeasurementPush>;
    let plan_source = EosPlanSource::new(&config.eos.base_url);

    let status = Arc::new(StatusShare::new(config.inverter.read_only));
    let clock: Arc<dyn Clock> = Arc::new(SystemClock);
    let sleeper: Arc<dyn Sleeper> = Arc::new(SystemSleeper);
    // The process-wide signal listener starts once, before the loop:
    // a signal that arrives during a tick is not lost (design.md
    // section 4).
    let shutdown: Arc<dyn ShutdownSignal> =
        Arc::new(SystemShutdown::start().context("cannot start the shutdown listener")?);

    let settings = LoopSettings {
        poll_interval: Duration::from_secs(config.control.polling_interval_s),
        plan_poll_interval: Duration::from_secs(config.control.plan_poll_interval_s),
        poll_fail_alarm_s: config.control.poll_fail_alarm_s,
    };

    // MQTT discovery and topics derive from the configured prefix
    // (design.md section 6).
    let telemetry = build_telemetry(config).context("cannot build the MQTT telemetry")?;

    let control_loop = ControlLoop::new(
        Box::new(device_control),
        Box::new(plan_source),
        push,
        telemetry,
        GuardConfig::from_config(config),
        config.eos.device_id.clone(),
        settings,
        clock,
        sleeper,
        shutdown,
        Arc::clone(&status),
    );

    Ok(BuiltAgent {
        control_loop,
        status,
    })
}

/// Builds the MQTT telemetry from the configuration, or `None` when
/// `mqtt.enabled = false`. The broker connection is lazy: an
/// unreachable broker at startup does not fail the build (the
/// rumqttc event loop reconnects on its own).
fn build_telemetry(config: &Config) -> anyhow::Result<Option<Arc<dyn TelemetryPublisher>>> {
    if !config.mqtt.enabled {
        log::info!("MQTT telemetry is disabled");
        return Ok(None);
    }

    let (host, port) = broker_address(&config.mqtt.broker_url)?;
    // The password comes from the environment (design.md section 5:
    // secrets are never in the config); the config names the
    // variable. The username may be set in the config.
    let password = match &config.mqtt.password_env {
        Some(var) => Some(std::env::var(var).with_context(|| {
            format!("the environment variable '{var}' is not set; it must hold the MQTT password")
        })?),
        None => None,
    };

    // The identity prefix is also the MQTT client ID.
    let identity = Identity::new(&config.mqtt.topic_prefix);
    // The publish queue keeps the latest message per topic in front
    // of the broker: the control loop never waits on the broker
    // (design.md section 6).
    let publisher = QueuedPublisher::start(Arc::new(RumqttPublisher::new(
        identity.client_id(),
        &host,
        port,
        config.mqtt.username.as_deref(),
        password.as_deref(),
    )));
    let telemetry = Arc::new(MqttTelemetry::new(
        identity,
        &config.mqtt.discovery_prefix,
        config.mqtt.discovery_enabled,
        config.mqtt.mappings.clone(),
        publisher,
    )?) as Arc<dyn TelemetryPublisher>;
    Ok(Some(telemetry))
}
