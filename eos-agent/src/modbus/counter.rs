//! The cumulative-counter meter source (design.md section 3.4,
//! ADR 0003).
//!
//! [`CounterRegisters`] reads the inverter's own cumulative registers
//! (`Total Grid Import` and friends, U32 x 0.1 kWh) plus SoC and
//! instantaneous watts through the vendored device-lib. The device-lib
//! applies scale and unit while parsing the registers
//! (`SensorDefinition::parse`), so this module only maps sensor names
//! to values — it does not re-implement scaling.

use anyhow::Context;
use device_lib::{ModbusDevice, SensorValue};

use crate::config::MeterConfig;
use crate::modbus::MeterSource;
use crate::types::{MeterCounters, MeterSnapshot, RawSensors, SoCSample};

/// The sensor names of one meter channel, from the `[meter]` config
/// section. Names refer to sensors in the device definition, so other
/// inverter models need only config changes.
#[derive(Debug, Clone)]
pub struct MeterChannels {
    /// Sensor name of the cumulative grid import counter.
    pub grid_import_sensor: String,
    /// Sensor name of the cumulative grid export counter.
    pub grid_export_sensor: String,
    /// Sensor name of the cumulative household load counter.
    pub load_sensor: String,
    /// Sensor name of the cumulative PV production counter.
    pub pv_sensor: String,
    /// Sensor name of the battery SoC.
    pub soc_sensor: String,
    /// Sensor name of the grid power (signed, watts).
    pub grid_power_sensor: String,
    /// Sensor name of the household load power (signed, watts).
    pub load_power_sensor: String,
    /// Sensor name of the battery power (signed, watts).
    pub battery_power_sensor: String,
    /// Sensor names of the PV string powers; the source sums them.
    /// An empty list gives no PV instantaneous watts.
    pub pv_power_sensors: Vec<String>,
}

impl From<&MeterConfig> for MeterChannels {
    fn from(config: &MeterConfig) -> Self {
        Self {
            grid_import_sensor: config.grid_import_sensor.clone(),
            grid_export_sensor: config.grid_export_sensor.clone(),
            load_sensor: config.load_sensor.clone(),
            pv_sensor: config.pv_sensor.clone(),
            soc_sensor: config.soc_sensor.clone(),
            grid_power_sensor: config.grid_power_sensor.clone(),
            load_power_sensor: config.load_power_sensor.clone(),
            battery_power_sensor: config.battery_power_sensor.clone(),
            pv_power_sensors: config.pv_power_sensors.clone(),
        }
    }
}

/// Reads the meter snapshot from the inverter's cumulative registers
/// (design.md section 3.4). Restart-proof: the counters live in the
/// inverter; the agent integrates no power (ADR 0003).
pub struct CounterRegisters {
    device: ModbusDevice,
    channels: MeterChannels,
}

impl CounterRegisters {
    /// A source over `device` with the channel names from `config`.
    pub fn new(device: ModbusDevice, config: &MeterConfig) -> Self {
        Self {
            device,
            channels: MeterChannels::from(config),
        }
    }
}

/// The numeric variants of a parsed sensor value. Text (mapped
/// registers) and Boolean (bitmask registers) are no numbers.
fn as_f64(value: &SensorValue) -> Option<f64> {
    match value {
        SensorValue::Float(value) => Some(*value),
        SensorValue::Integer(value) => Some(*value as f64),
        SensorValue::Unsigned(value) => Some(*value as f64),
        SensorValue::Boolean(_) | SensorValue::Text(_) | SensorValue::Array(_) => None,
    }
}

/// A required channel: the device reading must carry a number under
/// `name`. A missing sensor or a non-numeric value fails the whole
/// reading — the loop logs it and retries on the next tick.
fn required_f64(sensors: &RawSensors, name: &str, channel: &str) -> anyhow::Result<f64> {
    let value = sensors.get(name).with_context(|| {
        format!("sensor '{name}' of the {channel} channel is not in the device reading")
    })?;
    as_f64(value).with_context(|| {
        format!("sensor '{name}' of the {channel} channel gave no number: {value:?}")
    })
}

/// An optional channel: telemetry only, so a sensor the device lacks
/// (or a non-numeric value) degrades to `None`, never to a made-up
/// zero.
fn optional_f64(sensors: &RawSensors, name: &str) -> Option<f64> {
    match sensors.get(name) {
        Some(value) => as_f64(value),
        None => {
            log::debug!("sensor '{name}' is not in the device reading; no watts for it");
            None
        }
    }
}

#[async_trait::async_trait]
impl MeterSource for CounterRegisters {
    /// One reading cycle. The device-lib reads every sensor of the
    /// definition in one pass; this method maps the parsed values onto
    /// the snapshot channels and moves the full raw set into it.
    async fn read_snapshot(&mut self) -> anyhow::Result<MeterSnapshot> {
        // The stamp marks the sampling time: it sits BEFORE the
        // read, not after it. A read over many registers can take
        // seconds (block reads with timeout and backoff); a stamp
        // after the read would lag the data time, and the guard's
        // SoC freshness check would see the sample fresher than it
        // is (design.md section 3.4: the check must not be more
        // optimistic than the data time).
        let taken_at = chrono::Utc::now().fixed_offset();
        // The raw set keeps a stable name order (BTreeMap) for logs
        // and MQTT publication.
        let sensors: RawSensors = self
            .device
            .read_all()
            .await
            .context("cannot read the device sensors")?
            .into_iter()
            .collect();

        let counters = MeterCounters {
            grid_import_kwh: required_f64(
                &sensors,
                &self.channels.grid_import_sensor,
                "grid import",
            )?,
            grid_export_kwh: required_f64(
                &sensors,
                &self.channels.grid_export_sensor,
                "grid export",
            )?,
            load_kwh: required_f64(&sensors, &self.channels.load_sensor, "load")?,
            pv_production_kwh: required_f64(&sensors, &self.channels.pv_sensor, "PV production")?,
        };

        // An invalid SoC (outside 0..=100, including NaN from a broken
        // register reading) is NOT rejected here: the snapshot carries
        // it and the guard treats it as stale (design.md sections 3.2
        // and 3.4). Only a missing or non-numeric SoC sensor fails.
        let soc = SoCSample {
            soc_pct: required_f64(&sensors, &self.channels.soc_sensor, "SoC")?,
            taken_at,
        };

        // Instantaneous watts are for telemetry. PV power sums the
        // configured PV string sensors.
        let grid_w = optional_f64(&sensors, &self.channels.grid_power_sensor);
        let load_w = optional_f64(&sensors, &self.channels.load_power_sensor);
        let battery_w = optional_f64(&sensors, &self.channels.battery_power_sensor);
        let mut pv_parts = Vec::with_capacity(self.channels.pv_power_sensors.len());
        for name in &self.channels.pv_power_sensors {
            match optional_f64(&sensors, name) {
                Some(watts) => pv_parts.push(watts),
                // A missing string sensor makes the sum partial. The
                // operator must know: the total then looks complete.
                None => {
                    log::warn!("PV string sensor '{name}' is missing; the PV power sum is partial")
                }
            }
        }
        let pv_w = (!pv_parts.is_empty()).then(|| pv_parts.iter().sum());

        Ok(MeterSnapshot {
            counters,
            soc,
            pv_w,
            load_w,
            grid_w,
            battery_w,
            taken_at,
            sensors,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::MeterConfig;
    use chrono::{DateTime, FixedOffset};
    use device_lib::{DeviceConfig, MockRegisterInterface, RegisterInterface};
    use std::sync::{Arc, Mutex as StdMutex};
    use std::time::Duration;

    /// The delay of the slow mock reads: long enough that the test
    /// tells the sampling-time stamp before the read apart from the
    /// stamp after the read.
    const READ_DELAY: Duration = Duration::from_millis(50);

    /// A mock interface that delays every read and records the
    /// wall-clock times around it: the test checks that the snapshot
    /// stamps the sampling time before the read, not after it.
    struct SlowMock {
        inner: MockRegisterInterface,
        reads_started: Arc<StdMutex<Vec<DateTime<FixedOffset>>>>,
        reads_finished: Arc<StdMutex<Vec<DateTime<FixedOffset>>>>,
    }

    impl SlowMock {
        /// Record the time, pause, run the read, record the time.
        async fn delayed<T, F, Fut>(&self, read: F) -> Result<T, device_lib::Error>
        where
            F: FnOnce() -> Fut,
            Fut: std::future::Future<Output = Result<T, device_lib::Error>>,
        {
            self.reads_started
                .lock()
                .expect("lock")
                .push(chrono::Utc::now().fixed_offset());
            tokio::time::sleep(READ_DELAY).await;
            let result = read().await;
            self.reads_finished
                .lock()
                .expect("lock")
                .push(chrono::Utc::now().fixed_offset());
            result
        }
    }

    #[async_trait::async_trait]
    impl RegisterInterface for SlowMock {
        async fn read_registers(
            &self,
            address: u16,
            count: u16,
        ) -> Result<Vec<u16>, device_lib::Error> {
            self.delayed(|| self.inner.read_registers(address, count))
                .await
        }

        async fn read_input_registers(
            &self,
            address: u16,
            count: u16,
        ) -> Result<Vec<u16>, device_lib::Error> {
            self.delayed(|| self.inner.read_input_registers(address, count))
                .await
        }

        async fn read_coils(
            &self,
            address: u16,
            count: u16,
        ) -> Result<Vec<bool>, device_lib::Error> {
            self.delayed(|| self.inner.read_coils(address, count)).await
        }

        async fn read_discrete_inputs(
            &self,
            address: u16,
            count: u16,
        ) -> Result<Vec<bool>, device_lib::Error> {
            self.delayed(|| self.inner.read_discrete_inputs(address, count))
                .await
        }

        async fn write_register(&self, address: u16, value: u16) -> Result<(), device_lib::Error> {
            self.inner.write_register(address, value).await
        }

        async fn write_registers(
            &self,
            address: u16,
            values: &[u16],
        ) -> Result<(), device_lib::Error> {
            self.inner.write_registers(address, values).await
        }

        async fn write_coil(&self, address: u16, value: bool) -> Result<(), device_lib::Error> {
            self.inner.write_coil(address, value).await
        }
    }

    /// A device over a slow interface: the same Deye definition as
    /// `deye_device`.
    fn slow_device(slow: SlowMock) -> ModbusDevice {
        let config: DeviceConfig =
            toml::from_str(DEFINITION).expect("the Deye definition must parse");
        let sensors = config.resolve().expect("the Deye definition must resolve");
        ModbusDevice::new(Box::new(slow), sensors)
    }

    /// The real Deye device definition: the tests check the default
    /// channel names against it.
    const DEFINITION: &str = include_str!("../../assets/Sunsynk-3phase-device_definition.toml");

    /// A device over the mock register interface, with the sensors of
    /// the real Deye definition.
    fn deye_device(mock: MockRegisterInterface) -> ModbusDevice {
        let config: DeviceConfig =
            toml::from_str(DEFINITION).expect("the Deye definition must parse");
        let sensors = config.resolve().expect("the Deye definition must resolve");
        ModbusDevice::new(Box::new(mock), sensors)
    }

    /// Write a U32 (big endian) raw value into the mock registers.
    /// Writes a U32 in the firmware word order: the low word sits at
    /// the lower register address.
    fn put_u32(regs: &mut std::collections::HashMap<u16, u16>, address: u16, value: u32) {
        regs.insert(address, value as u16);
        regs.insert(address + 1, (value >> 16) as u16);
    }

    fn channels() -> MeterChannels {
        MeterChannels::from(&MeterConfig::default())
    }

    #[test]
    fn as_f64_accepts_only_the_numeric_variants() {
        assert_eq!(as_f64(&SensorValue::Float(1.5)), Some(1.5));
        assert_eq!(as_f64(&SensorValue::Integer(-3)), Some(-3.0));
        assert_eq!(as_f64(&SensorValue::Unsigned(42)), Some(42.0));
        assert_eq!(as_f64(&SensorValue::Boolean(true)), None);
        assert_eq!(as_f64(&SensorValue::Text("ON".to_string())), None);
        assert_eq!(as_f64(&SensorValue::Array(vec![1, 2])), None);
    }

    #[test]
    fn default_channel_names_exist_in_the_deye_definition() {
        // The device needs no registers for this check.
        let device = deye_device(MockRegisterInterface::new());
        let channels = channels();
        let required = [
            channels.grid_import_sensor.as_str(),
            channels.grid_export_sensor.as_str(),
            channels.load_sensor.as_str(),
            channels.pv_sensor.as_str(),
            channels.soc_sensor.as_str(),
            channels.grid_power_sensor.as_str(),
            channels.load_power_sensor.as_str(),
            channels.battery_power_sensor.as_str(),
        ];
        for name in required {
            assert!(
                device.has_register(name),
                "the Deye definition must know '{name}'"
            );
        }
        for name in &channels.pv_power_sensors {
            assert!(
                device.has_register(name),
                "the Deye definition must know '{name}'"
            );
        }
    }

    #[tokio::test]
    async fn the_snapshot_carries_counters_soc_watts_and_the_raw_set() {
        let mock = MockRegisterInterface::new();
        {
            let mut regs = mock.registers.lock().await;
            put_u32(&mut regs, 522, 10000);
            put_u32(&mut regs, 524, 20000);
            put_u32(&mut regs, 527, 30000);
            put_u32(&mut regs, 534, 40000);
            regs.insert(588, 42); // Battery 1 SOC
            regs.insert(625, 500); // Grid power, I16 x -1
            regs.insert(653, 800); // Load power
            regs.insert(590, 250); // Battery 1 power, I16 x -1
            regs.insert(672, 100); // PV1..4 power, x 1
            regs.insert(673, 200);
            regs.insert(674, 300);
            regs.insert(675, 400);
        }
        let mut source = CounterRegisters::new(deye_device(mock), &MeterConfig::default());

        let before = chrono::Utc::now();
        let snapshot = source
            .read_snapshot()
            .await
            .expect("the synthetic reading must succeed");

        // Counters: device-lib applies the 0.1 scale (ADR 0003: read,
        // do not re-implement scaling).
        assert_eq!(snapshot.counters.grid_import_kwh, 1000.0);
        assert_eq!(snapshot.counters.grid_export_kwh, 2000.0);
        assert_eq!(snapshot.counters.load_kwh, 3000.0);
        assert_eq!(snapshot.counters.pv_production_kwh, 4000.0);

        // SoC and its timestamp.
        assert_eq!(snapshot.soc.soc_pct, 42.0);
        assert!(snapshot.soc.taken_at >= before.fixed_offset());

        // Signed instantaneous watts.
        assert_eq!(snapshot.grid_w, Some(-500.0));
        assert_eq!(snapshot.load_w, Some(800.0));
        assert_eq!(snapshot.battery_w, Some(-250.0));
        assert_eq!(snapshot.pv_w, Some(1000.0));

        // The raw set is complete: every sensor of the definition is
        // in the snapshot, in the parsed device-lib form.
        assert_eq!(
            snapshot.sensors.get("Battery 1 SOC"),
            Some(&SensorValue::Unsigned(42))
        );
        assert_eq!(
            snapshot.sensors.get("Total Grid Import"),
            Some(&SensorValue::Float(1000.0))
        );
        assert_eq!(
            snapshot.sensors.get("Grid Connected"),
            Some(&SensorValue::Boolean(false))
        );
        assert!(!snapshot.sensors.is_empty());
    }

    #[tokio::test]
    async fn the_snapshot_stamps_the_sampling_time_before_the_read() {
        let inner = MockRegisterInterface::new();
        {
            let mut regs = inner.registers.lock().await;
            put_u32(&mut regs, 522, 10000);
            put_u32(&mut regs, 524, 20000);
            put_u32(&mut regs, 527, 30000);
            put_u32(&mut regs, 534, 40000);
            regs.insert(588, 42); // Battery 1 SOC
        }
        let reads_started: Arc<StdMutex<Vec<DateTime<FixedOffset>>>> =
            Arc::new(StdMutex::new(Vec::new()));
        let reads_finished: Arc<StdMutex<Vec<DateTime<FixedOffset>>>> =
            Arc::new(StdMutex::new(Vec::new()));
        let slow = SlowMock {
            inner,
            reads_started: Arc::clone(&reads_started),
            reads_finished: Arc::clone(&reads_finished),
        };
        let mut source = CounterRegisters::new(slow_device(slow), &MeterConfig::default());

        let snapshot = source
            .read_snapshot()
            .await
            .expect("the synthetic reading must succeed");

        let started = reads_started.lock().expect("lock");
        let finished = reads_finished.lock().expect("lock");
        assert!(
            !started.is_empty(),
            "the reading must hit the slow interface"
        );
        // The stamp marks the sampling time: it sits before the read
        // started, never after it. A stamp after the read would lag
        // the data time by the read duration (block reads over many
        // registers can take seconds), and the guard's freshness
        // check would see the sample fresher than it is.
        for start in started.iter() {
            assert!(
                snapshot.taken_at <= *start,
                "the sample stamp must not sit after the read start"
            );
        }
        for end in finished.iter() {
            assert!(
                snapshot.taken_at < *end,
                "the sample stamp must sit before the read end"
            );
        }
    }

    #[tokio::test]
    async fn an_invalid_soc_still_lands_in_the_snapshot() {
        // The guard treats invalid SoC as stale; the source must not
        // reject it here (design.md section 3.4).
        let mock = MockRegisterInterface::new();
        mock.registers.lock().await.insert(588, 150);
        let mut source = CounterRegisters::new(deye_device(mock), &MeterConfig::default());
        let snapshot = source
            .read_snapshot()
            .await
            .expect("an out-of-range SoC must not fail the reading");
        assert_eq!(snapshot.soc.soc_pct, 150.0);
    }

    #[tokio::test]
    async fn a_missing_optional_power_sensor_degrades_to_none() {
        let mock = MockRegisterInterface::new();
        let config = MeterConfig {
            grid_power_sensor: "No such power".to_string(),
            ..MeterConfig::default()
        };
        let mut source = CounterRegisters::new(deye_device(mock), &config);
        let snapshot = source
            .read_snapshot()
            .await
            .expect("a missing optional sensor must not fail the reading");
        assert_eq!(snapshot.grid_w, None);
        // The other channels still work; the mock reads zero.
        assert_eq!(snapshot.load_w, Some(0.0));
    }

    #[tokio::test]
    async fn an_empty_pv_power_list_gives_no_pv_watts() {
        let config = MeterConfig {
            pv_power_sensors: vec![],
            ..MeterConfig::default()
        };
        let mut source = CounterRegisters::new(deye_device(MockRegisterInterface::new()), &config);
        let snapshot = source
            .read_snapshot()
            .await
            .expect("no PV power sensors must not fail the reading");
        assert_eq!(snapshot.pv_w, None);
    }

    #[tokio::test]
    async fn a_missing_required_sensor_is_an_error() {
        let config = MeterConfig {
            grid_import_sensor: "No such counter".to_string(),
            ..MeterConfig::default()
        };
        let mut source = CounterRegisters::new(deye_device(MockRegisterInterface::new()), &config);
        let error = source.read_snapshot().await.expect_err("must fail");
        assert!(error.to_string().contains("No such counter"));
    }
}
