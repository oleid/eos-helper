//! Configuration for eos-agent (design.md section 5).
//!
//! eos-agent owns the hardware truths and the runtime knobs. EOS owns
//! the planning parameters; they are not part of this file. Secrets
//! (API keys, MQTT credentials) come from the environment, never from
//! this config.

use std::path::{Path, PathBuf};

use serde::Deserialize;
use thiserror::Error;

/// All errors that can occur while loading the configuration.
#[derive(Debug, Error)]
pub enum ConfigError {
    #[error("config file '{path}' is not readable: {reason}")]
    Read { path: String, reason: String },

    #[error("config syntax error: {0}")]
    Syntax(#[from] toml::de::Error),

    #[error("value for '{field}' must not be empty")]
    Empty { field: &'static str },

    #[error("value for '{field}' must be greater than zero")]
    NotPositive { field: &'static str },

    #[error("soc.min_pct must be smaller than soc.max_pct")]
    SocRange,

    #[error("soc.min_pct and soc.max_pct must be within 0..=100")]
    SocBounds,

    #[error("soc.hysteresis_pct must be greater than zero and at most 100")]
    SocHysteresis,

    #[error("eos.base_url must be an http or https URL: '{0}'")]
    BaseUrl(String),

    #[error("mqtt.mappings[{index}].regex '{pattern}' is not a valid regular expression")]
    InvalidRegex { index: usize, pattern: String },
}

/// The full configuration file.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub inverter: InverterConfig,
    #[serde(default)]
    pub meter: MeterConfig,
    #[serde(default)]
    pub grid: GridConfig,
    #[serde(default)]
    pub soc: SocConfig,
    #[serde(default)]
    pub control: ControlConfig,
    #[serde(default)]
    pub eos: EosConfig,
    #[serde(default)]
    pub mqtt: MqttConfig,
}

impl Default for MeterConfig {
    fn default() -> Self {
        Self {
            grid_import_sensor: default_grid_import_sensor(),
            grid_export_sensor: default_grid_export_sensor(),
            load_sensor: default_load_sensor(),
            pv_sensor: default_pv_sensor(),
            soc_sensor: default_soc_sensor(),
            grid_power_sensor: default_grid_power_sensor(),
            load_power_sensor: default_load_power_sensor(),
            battery_power_sensor: default_battery_power_sensor(),
            pv_power_sensors: default_pv_power_sensors(),
        }
    }
}

impl Default for GridConfig {
    fn default() -> Self {
        Self {
            import_limit_w: default_grid_import_limit_w(),
            export_limit_w: default_grid_export_limit_w(),
        }
    }
}

impl Default for SocConfig {
    fn default() -> Self {
        Self {
            min_pct: default_soc_min_pct(),
            max_pct: default_soc_max_pct(),
            hysteresis_pct: default_soc_hysteresis_pct(),
            max_age_s: default_soc_max_age_s(),
        }
    }
}

impl Default for ControlConfig {
    fn default() -> Self {
        Self {
            polling_interval_s: default_polling_interval_s(),
            plan_poll_interval_s: default_plan_poll_interval_s(),
            poll_fail_alarm_s: default_poll_fail_alarm_s(),
        }
    }
}

impl Default for EosConfig {
    fn default() -> Self {
        Self {
            base_url: default_eos_base_url(),
            grid_import_key: default_grid_import_key(),
            grid_export_key: default_grid_export_key(),
            load_key: default_load_key(),
            pv_production_key: default_pv_production_key(),
            device_id: default_device_id(),
        }
    }
}

impl Default for MqttConfig {
    fn default() -> Self {
        Self {
            enabled: default_mqtt_enabled(),
            broker_url: default_mqtt_broker_url(),
            topic_prefix: default_mqtt_topic_prefix(),
            discovery_enabled: default_mqtt_discovery_enabled(),
            discovery_prefix: default_mqtt_discovery_prefix(),
            username: None,
            password_env: None,
            mappings: Vec::new(),
        }
    }
}

/// Hardware truths and runtime knobs of the battery inverter.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InverterConfig {
    /// Serial port for Modbus RTU, e.g. `/dev/ttyACM0`.
    #[serde(default = "default_tty")]
    pub tty: String,
    /// Path to the device definition TOML. Required.
    pub device_definition_path: PathBuf,
    /// Nominal battery voltage in volts; used for the W-to-A conversion.
    #[serde(default = "default_nominal_voltage_v")]
    pub nominal_voltage_v: f64,
    /// Hard current ceiling for the control registers, in amps.
    #[serde(default = "default_max_register_current_a")]
    pub max_register_current_a: f64,
    /// Rated charge power of the battery system, in watts.
    #[serde(default = "default_rated_charge_power_w")]
    pub rated_charge_power_w: f64,
    /// Rated discharge power of the battery system, in watts.
    #[serde(default = "default_rated_discharge_power_w")]
    pub rated_discharge_power_w: f64,
    /// true: log all writes but write nothing (shadow operation).
    #[serde(default = "default_read_only")]
    pub read_only: bool,
    /// Sensor name of the max charge current register (amps). Phase 1
    /// writes this register and the discharge register only
    /// (design.md section 3.1).
    #[serde(default = "default_charge_current_sensor")]
    pub charge_current_sensor: String,
    /// Sensor name of the max discharge current register (amps).
    #[serde(default = "default_discharge_current_sensor")]
    pub discharge_current_sensor: String,
    /// Modbus RTU baud rate of the serial link.
    #[serde(default = "default_modbus_baud")]
    pub modbus_baud: u32,
    /// Modbus RTU slave id of the inverter.
    #[serde(default = "default_modbus_slave_id")]
    pub modbus_slave_id: u8,
}

/// The sensor names of the meter source (design.md section 3.4).
///
/// The names refer to sensors in the device definition. Other inverter
/// models need only config changes, no code changes. The counter,
/// SoC and load/grid/battery power names are required; the PV power
/// list may be empty (a device definition with one total PV power
/// sensor lists that one name), and an empty list or a name the
/// device lacks gives no PV instantaneous watts (telemetry only).
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MeterConfig {
    /// Sensor name of the cumulative grid import counter.
    #[serde(default = "default_grid_import_sensor")]
    pub grid_import_sensor: String,
    /// Sensor name of the cumulative grid export counter.
    #[serde(default = "default_grid_export_sensor")]
    pub grid_export_sensor: String,
    /// Sensor name of the cumulative household load counter.
    #[serde(default = "default_load_sensor")]
    pub load_sensor: String,
    /// Sensor name of the cumulative PV production counter.
    #[serde(default = "default_pv_sensor")]
    pub pv_sensor: String,
    /// Sensor name of the battery SoC.
    #[serde(default = "default_soc_sensor")]
    pub soc_sensor: String,
    /// Sensor name of the grid power (signed, watts).
    #[serde(default = "default_grid_power_sensor")]
    pub grid_power_sensor: String,
    /// Sensor name of the household load power (signed, watts).
    #[serde(default = "default_load_power_sensor")]
    pub load_power_sensor: String,
    /// Sensor name of the battery power (signed, watts).
    #[serde(default = "default_battery_power_sensor")]
    pub battery_power_sensor: String,
    /// Sensor names of the PV string powers (watts); the meter source
    /// sums them into one PV power.
    #[serde(default = "default_pv_power_sensors")]
    pub pv_power_sensors: Vec<String>,
}

/// Hard grid limits that the guard clamps to.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GridConfig {
    /// Maximum grid import power, in watts.
    #[serde(default = "default_grid_import_limit_w")]
    pub import_limit_w: f64,
    /// Maximum grid export power, in watts.
    #[serde(default = "default_grid_export_limit_w")]
    pub export_limit_w: f64,
}

/// Technical SoC bounds and freshness for the guard.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SocConfig {
    /// Lower SoC bound, in percent.
    #[serde(default = "default_soc_min_pct")]
    pub min_pct: f64,
    /// Upper SoC bound, in percent.
    #[serde(default = "default_soc_max_pct")]
    pub max_pct: f64,
    /// Hysteresis band for the charge ceiling near `max_pct`, in
    /// percentage points. The guard stops charging at `max_pct` and
    /// only resumes at `max_pct - hysteresis_pct` (design.md section
    /// 5).
    #[serde(default = "default_soc_hysteresis_pct")]
    pub hysteresis_pct: f64,
    /// A SoC older than this (seconds) is stale.
    #[serde(default = "default_soc_max_age_s")]
    pub max_age_s: u64,
}

/// Runtime cadence knobs.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ControlConfig {
    /// Interval between two device poll cycles, in seconds.
    #[serde(default = "default_polling_interval_s")]
    pub polling_interval_s: u64,
    /// Interval between two plan polls, in seconds.
    #[serde(default = "default_plan_poll_interval_s")]
    pub plan_poll_interval_s: u64,
    /// Sustained device read failure age, in seconds, that raises the
    /// device failure alarm (design.md section 4: a Modbus read
    /// failure skips the tick and keeps the last-known limits; the
    /// alarm fires when the failure streak is this old).
    #[serde(default = "default_poll_fail_alarm_s")]
    pub poll_fail_alarm_s: u64,
}

/// Connection and key names for the EOS planner.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EosConfig {
    /// Base URL of the EOS REST endpoint.
    #[serde(default = "default_eos_base_url")]
    pub base_url: String,
    /// Measurement key for the grid import counter.
    #[serde(default = "default_grid_import_key")]
    pub grid_import_key: String,
    /// Measurement key for the grid export counter.
    #[serde(default = "default_grid_export_key")]
    pub grid_export_key: String,
    /// Measurement key for the load counter.
    #[serde(default = "default_load_key")]
    pub load_key: String,
    /// Measurement key for the PV production counter.
    #[serde(default = "default_pv_production_key")]
    pub pv_production_key: String,
    /// The single storage device id in the plan.
    #[serde(default = "default_device_id")]
    pub device_id: String,
}

impl EosConfig {
    /// The SoC measurement key. The convention is
    /// `<device_id>-soc-factor` (design.md section 3.5).
    pub fn soc_key(&self) -> String {
        format!("{}-soc-factor", self.device_id)
    }
}

/// MQTT telemetry and Home Assistant discovery.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MqttConfig {
    /// false: publish no MQTT telemetry.
    #[serde(default = "default_mqtt_enabled")]
    pub enabled: bool,
    /// Broker URL, e.g. `mqtt://127.0.0.1:1883`.
    #[serde(default = "default_mqtt_broker_url")]
    pub broker_url: String,
    /// Identity prefix for discovery paths, unique-ids and topics.
    #[serde(default = "default_mqtt_topic_prefix")]
    pub topic_prefix: String,
    /// true: send the Home Assistant discovery config once at startup
    /// (the reference default).
    #[serde(default = "default_mqtt_discovery_enabled")]
    pub discovery_enabled: bool,
    /// The Home Assistant discovery root, e.g.
    /// `homeassistant/device/<prefix>/config`.
    #[serde(default = "default_mqtt_discovery_prefix")]
    pub discovery_prefix: String,
    /// The MQTT username; `None` means an anonymous connection.
    #[serde(default)]
    pub username: Option<String>,
    /// Name of the environment variable that holds the MQTT password
    /// (design.md section 5: secrets come from the environment, never
    /// from this config). `None` means an anonymous connection.
    #[serde(default)]
    pub password_env: Option<String>,
    /// Class mappings for the raw sensors: the first regex that
    /// matches a sensor name sets the Home Assistant classes of its
    /// component (the reference shape).
    #[serde(default)]
    pub mappings: Vec<MqttMapping>,
}

/// One class mapping for the raw sensors (the reference shape).
#[derive(Debug, Deserialize, Clone)]
#[serde(deny_unknown_fields)]
pub struct MqttMapping {
    /// The regular expression that matches a sensor name.
    pub regex: String,
    /// The Home Assistant `device_class`; `None`: none.
    #[serde(default)]
    pub device_class: Option<String>,
    /// The unit of measurement; `None`: none.
    #[serde(default)]
    pub unit: Option<String>,
    /// The Home Assistant `state_class`; `None`: none.
    #[serde(default)]
    pub state_class: Option<String>,
}

fn default_tty() -> String {
    "/dev/ttyACM0".to_string()
}
fn default_nominal_voltage_v() -> f64 {
    307.2
}
fn default_max_register_current_a() -> f64 {
    38.0
}
fn default_rated_charge_power_w() -> f64 {
    11674.0
}
fn default_rated_discharge_power_w() -> f64 {
    11674.0
}
fn default_read_only() -> bool {
    true
}
fn default_charge_current_sensor() -> String {
    "Battery Max Charge current".to_string()
}
fn default_discharge_current_sensor() -> String {
    "Battery Max Discharge current".to_string()
}
fn default_grid_import_sensor() -> String {
    "Total Grid Import".to_string()
}
fn default_grid_export_sensor() -> String {
    "Total Grid Export".to_string()
}
fn default_load_sensor() -> String {
    "Total Load Energy".to_string()
}
fn default_pv_sensor() -> String {
    "Total PV Energy".to_string()
}
fn default_soc_sensor() -> String {
    "Battery 1 SOC".to_string()
}
fn default_grid_power_sensor() -> String {
    "Grid power".to_string()
}
fn default_load_power_sensor() -> String {
    "Load power".to_string()
}
fn default_battery_power_sensor() -> String {
    "Battery 1 power".to_string()
}
fn default_pv_power_sensors() -> Vec<String> {
    vec![
        "PV1 power".to_string(),
        "PV2 power".to_string(),
        "PV3 power".to_string(),
        "PV4 power".to_string(),
    ]
}
fn default_grid_import_limit_w() -> f64 {
    11000.0
}
fn default_grid_export_limit_w() -> f64 {
    16000.0
}
fn default_soc_min_pct() -> f64 {
    15.0
}
fn default_soc_max_pct() -> f64 {
    95.0
}
fn default_soc_hysteresis_pct() -> f64 {
    0.5
}
fn default_soc_max_age_s() -> u64 {
    300
}
fn default_polling_interval_s() -> u64 {
    60
}
fn default_plan_poll_interval_s() -> u64 {
    60
}
fn default_poll_fail_alarm_s() -> u64 {
    300
}
/// The Deye dongle on the production host speaks 9600 baud
/// The Deye dongle defaults to this value.
fn default_modbus_baud() -> u32 {
    9600
}
fn default_modbus_slave_id() -> u8 {
    1
}
fn default_eos_base_url() -> String {
    "http://127.0.0.1:8503".to_string()
}
fn default_grid_import_key() -> String {
    "eos-grid-import".to_string()
}
fn default_grid_export_key() -> String {
    "eos-grid-export".to_string()
}
fn default_load_key() -> String {
    "eos-load".to_string()
}
fn default_pv_production_key() -> String {
    "eos-pv-production".to_string()
}
fn default_device_id() -> String {
    "battery1".to_string()
}
fn default_mqtt_enabled() -> bool {
    true
}
fn default_mqtt_broker_url() -> String {
    "mqtt://127.0.0.1:1883".to_string()
}
fn default_mqtt_topic_prefix() -> String {
    "eos-agent".to_string()
}
fn default_mqtt_discovery_enabled() -> bool {
    true
}
fn default_mqtt_discovery_prefix() -> String {
    "homeassistant".to_string()
}

impl Config {
    /// Read a config file, parse it, resolve the relative device
    /// definition path, and validate it.
    pub fn load(path: &Path) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path).map_err(|e| ConfigError::Read {
            path: path.display().to_string(),
            reason: e.to_string(),
        })?;
        let mut config = Self::parse_str(&text)?;
        config.resolve_definition_path(path);
        Ok(config)
    }

    /// A relative `device_definition_path` resolves against the
    /// directory of the config file (the forecast-daemon pattern); an
    /// absolute path stays as it is. Resolving against the working
    /// directory instead would break a start from another directory
    /// (for example the systemd unit).
    fn resolve_definition_path(&mut self, config_path: &Path) {
        if self.inverter.device_definition_path.is_relative() {
            if let Some(dir) = config_path.parent() {
                self.inverter.device_definition_path =
                    dir.join(&self.inverter.device_definition_path);
            }
        }
    }

    /// Parse config text and validate it.
    pub fn parse_str(text: &str) -> Result<Self, ConfigError> {
        let config: Config = toml::from_str(text)?;
        config.validate()?;
        Ok(config)
    }

    /// Check all values. The first problem ends the check.
    fn validate(&self) -> Result<(), ConfigError> {
        self.inverter.validate()?;
        self.meter.validate()?;
        self.grid.validate()?;
        self.soc.validate()?;
        self.control.validate()?;
        self.eos.validate()?;
        self.mqtt.validate()?;
        Ok(())
    }
}

fn require_positive(value: f64, field: &'static str) -> Result<(), ConfigError> {
    if value > 0.0 && value.is_finite() {
        Ok(())
    } else {
        Err(ConfigError::NotPositive { field })
    }
}

fn require_non_empty(value: &str, field: &'static str) -> Result<(), ConfigError> {
    if value.trim().is_empty() {
        Err(ConfigError::Empty { field })
    } else {
        Ok(())
    }
}

fn require_path_non_empty(path: &Path, field: &'static str) -> Result<(), ConfigError> {
    if path.as_os_str().is_empty() {
        Err(ConfigError::Empty { field })
    } else {
        Ok(())
    }
}

impl InverterConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        require_non_empty(&self.tty, "inverter.tty")?;
        require_path_non_empty(
            &self.device_definition_path,
            "inverter.device_definition_path",
        )?;
        require_positive(self.nominal_voltage_v, "inverter.nominal_voltage_v")?;
        require_positive(
            self.max_register_current_a,
            "inverter.max_register_current_a",
        )?;
        require_positive(self.rated_charge_power_w, "inverter.rated_charge_power_w")?;
        require_positive(
            self.rated_discharge_power_w,
            "inverter.rated_discharge_power_w",
        )?;
        require_non_empty(
            &self.charge_current_sensor,
            "inverter.charge_current_sensor",
        )?;
        require_non_empty(
            &self.discharge_current_sensor,
            "inverter.discharge_current_sensor",
        )?;
        if self.modbus_baud == 0 {
            return Err(ConfigError::NotPositive {
                field: "inverter.modbus_baud",
            });
        }
        if self.modbus_slave_id == 0 {
            return Err(ConfigError::NotPositive {
                field: "inverter.modbus_slave_id",
            });
        }
        Ok(())
    }
}

impl MeterConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        require_non_empty(&self.grid_import_sensor, "meter.grid_import_sensor")?;
        require_non_empty(&self.grid_export_sensor, "meter.grid_export_sensor")?;
        require_non_empty(&self.load_sensor, "meter.load_sensor")?;
        require_non_empty(&self.pv_sensor, "meter.pv_sensor")?;
        require_non_empty(&self.soc_sensor, "meter.soc_sensor")?;
        require_non_empty(&self.grid_power_sensor, "meter.grid_power_sensor")?;
        require_non_empty(&self.load_power_sensor, "meter.load_power_sensor")?;
        require_non_empty(&self.battery_power_sensor, "meter.battery_power_sensor")?;
        for name in &self.pv_power_sensors {
            if name.trim().is_empty() {
                return Err(ConfigError::Empty {
                    field: "meter.pv_power_sensors",
                });
            }
        }
        Ok(())
    }
}

impl GridConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        require_positive(self.import_limit_w, "grid.import_limit_w")?;
        require_positive(self.export_limit_w, "grid.export_limit_w")?;
        Ok(())
    }
}

impl SocConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        if !(0.0..=100.0).contains(&self.min_pct) || !(0.0..=100.0).contains(&self.max_pct) {
            return Err(ConfigError::SocBounds);
        }
        if self.min_pct >= self.max_pct {
            return Err(ConfigError::SocRange);
        }
        if !(self.hysteresis_pct > 0.0 && self.hysteresis_pct <= 100.0) {
            return Err(ConfigError::SocHysteresis);
        }
        if self.max_age_s == 0 {
            return Err(ConfigError::NotPositive {
                field: "soc.max_age_s",
            });
        }
        Ok(())
    }
}

impl ControlConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        if self.polling_interval_s == 0 {
            return Err(ConfigError::NotPositive {
                field: "control.polling_interval_s",
            });
        }
        if self.plan_poll_interval_s == 0 {
            return Err(ConfigError::NotPositive {
                field: "control.plan_poll_interval_s",
            });
        }
        if self.poll_fail_alarm_s == 0 {
            return Err(ConfigError::NotPositive {
                field: "control.poll_fail_alarm_s",
            });
        }
        Ok(())
    }
}

impl EosConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        let url = url::Url::parse(&self.base_url)
            .map_err(|_| ConfigError::BaseUrl(self.base_url.clone()))?;
        if !matches!(url.scheme(), "http" | "https") {
            return Err(ConfigError::BaseUrl(self.base_url.clone()));
        }
        require_non_empty(&self.grid_import_key, "eos.grid_import_key")?;
        require_non_empty(&self.grid_export_key, "eos.grid_export_key")?;
        require_non_empty(&self.load_key, "eos.load_key")?;
        require_non_empty(&self.pv_production_key, "eos.pv_production_key")?;
        require_non_empty(&self.device_id, "eos.device_id")?;
        Ok(())
    }
}

impl MqttConfig {
    fn validate(&self) -> Result<(), ConfigError> {
        if self.enabled {
            require_non_empty(&self.broker_url, "mqtt.broker_url")?;
        }
        require_non_empty(&self.topic_prefix, "mqtt.topic_prefix")?;
        if self.discovery_enabled {
            require_non_empty(&self.discovery_prefix, "mqtt.discovery_prefix")?;
        }
        if let Some(username) = &self.username {
            require_non_empty(username, "mqtt.username")?;
        }
        for (index, mapping) in self.mappings.iter().enumerate() {
            if regex::Regex::new(&mapping.regex).is_err() {
                return Err(ConfigError::InvalidRegex {
                    index,
                    pattern: mapping.regex.clone(),
                });
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A minimal valid config text. `extra` adds more keys or
    /// sections after the inverter section.
    fn config_text(extra: &str) -> String {
        format!(
            r#"[inverter]
device_definition_path = "assets/Sunsynk-3phase-device_definition.toml"
{extra}
"#
        )
    }

    fn parse_extra(extra: &str) -> Result<Config, ConfigError> {
        Config::parse_str(&config_text(extra))
    }

    #[test]
    fn example_config_parses_with_sample_values() {
        let text = include_str!("../../examples/config/eos-agent.toml");
        let config = Config::parse_str(text).expect("example config must be valid");

        assert_eq!(config.inverter.tty, "/dev/ttyACM0");
        assert_eq!(
            config.inverter.device_definition_path,
            PathBuf::from("assets/Sunsynk-3phase-device_definition.toml")
        );
        assert_eq!(config.inverter.nominal_voltage_v, 307.2);
        assert_eq!(config.inverter.max_register_current_a, 38.0);
        assert_eq!(config.inverter.rated_charge_power_w, 11674.0);
        assert_eq!(config.inverter.rated_discharge_power_w, 11674.0);
        assert!(config.inverter.read_only);

        // The example config keeps the meter defaults; assert them so
        // a broken example fails here.
        assert_eq!(config.meter.grid_import_sensor, "Total Grid Import");
        assert_eq!(config.meter.soc_sensor, "Battery 1 SOC");
        assert_eq!(
            config.meter.pv_power_sensors,
            vec!["PV1 power", "PV2 power", "PV3 power", "PV4 power"]
        );

        assert_eq!(config.grid.import_limit_w, 11000.0);
        assert_eq!(config.grid.export_limit_w, 16000.0);

        assert_eq!(config.soc.min_pct, 15.0);
        assert_eq!(config.soc.max_pct, 95.0);
        assert_eq!(config.soc.hysteresis_pct, 0.5);
        assert_eq!(config.soc.max_age_s, 300);

        assert_eq!(config.control.polling_interval_s, 60);
        assert_eq!(config.control.plan_poll_interval_s, 60);
        assert_eq!(config.control.poll_fail_alarm_s, 300);

        assert_eq!(config.eos.base_url, "http://localhost:8503");
        assert_eq!(config.eos.grid_import_key, "eos-grid-import");
        assert_eq!(config.eos.grid_export_key, "eos-grid-export");
        assert_eq!(config.eos.load_key, "eos-load");
        assert_eq!(config.eos.pv_production_key, "eos-pv-production");
        assert_eq!(config.eos.device_id, "battery1");
        assert_eq!(config.eos.soc_key(), "battery1-soc-factor");

        assert!(config.mqtt.enabled);
        assert_eq!(config.mqtt.broker_url, "mqtt://localhost:1883");
        assert_eq!(config.mqtt.topic_prefix, "eos-agent");
        assert_eq!(config.mqtt.username.as_deref(), Some("hamqtt"));
        assert_eq!(config.mqtt.password_env.as_deref(), Some("MQTT_PASSWORD"));
    }

    #[test]
    fn sections_use_defaults_when_keys_are_absent() {
        let config = parse_extra("").expect("minimal config must be valid");
        assert_eq!(config.inverter.tty, "/dev/ttyACM0");
        assert!(config.inverter.read_only);
        assert_eq!(config.grid.import_limit_w, 11000.0);
        assert_eq!(config.soc.max_age_s, 300);
        assert_eq!(config.soc.hysteresis_pct, 0.5);
        assert_eq!(config.control.polling_interval_s, 60);
        assert_eq!(config.eos.base_url, "http://127.0.0.1:8503");
        assert_eq!(config.eos.soc_key(), "battery1-soc-factor");
        assert!(config.mqtt.enabled);
    }

    #[test]
    fn mqtt_topic_prefix_defaults_to_eos_agent() {
        let config = parse_extra("").expect("minimal config must be valid");
        assert_eq!(config.mqtt.topic_prefix, "eos-agent");
    }

    #[test]
    fn meter_section_defaults_to_the_deye_sensor_names() {
        let config = parse_extra("").expect("minimal config must be valid");
        assert_eq!(config.meter.grid_import_sensor, "Total Grid Import");
        assert_eq!(config.meter.grid_export_sensor, "Total Grid Export");
        assert_eq!(config.meter.load_sensor, "Total Load Energy");
        assert_eq!(config.meter.pv_sensor, "Total PV Energy");
        assert_eq!(config.meter.soc_sensor, "Battery 1 SOC");
        assert_eq!(config.meter.grid_power_sensor, "Grid power");
        assert_eq!(config.meter.load_power_sensor, "Load power");
        assert_eq!(config.meter.battery_power_sensor, "Battery 1 power");
        assert_eq!(
            config.meter.pv_power_sensors,
            vec!["PV1 power", "PV2 power", "PV3 power", "PV4 power"]
        );
    }

    #[test]
    fn meter_section_accepts_custom_sensor_names() {
        let config = parse_extra(
            r#"
[meter]
grid_import_sensor = "Grid Import Total"
pv_power_sensors = ["PV power"]
"#,
        )
        .expect("custom meter names must be valid");
        assert_eq!(config.meter.grid_import_sensor, "Grid Import Total");
        assert_eq!(config.meter.pv_power_sensors, vec!["PV power"]);
    }

    #[test]
    fn meter_unknown_keys_are_rejected() {
        let result = parse_extra("[meter]\nnope = 1");
        assert!(matches!(result, Err(ConfigError::Syntax(_))));
    }

    #[test]
    fn empty_meter_sensor_names_are_rejected() {
        let result = parse_extra("[meter]\ngrid_import_sensor = \"  \"");
        assert!(matches!(
            result,
            Err(ConfigError::Empty {
                field: "meter.grid_import_sensor"
            })
        ));
        let result = parse_extra("[meter]\nsoc_sensor = \"\"");
        assert!(matches!(
            result,
            Err(ConfigError::Empty {
                field: "meter.soc_sensor"
            })
        ));
    }

    #[test]
    fn empty_pv_power_sensor_name_is_rejected() {
        let result = parse_extra("[meter]\npv_power_sensors = [\"\"]");
        assert!(matches!(
            result,
            Err(ConfigError::Empty {
                field: "meter.pv_power_sensors"
            })
        ));
    }

    #[test]
    fn an_empty_pv_power_list_is_allowed() {
        let config = parse_extra("[meter]\npv_power_sensors = []").expect("must be valid");
        assert!(config.meter.pv_power_sensors.is_empty());
    }

    #[test]
    fn invalid_syntax_is_rejected() {
        let result = Config::parse_str("this is not toml [[[");
        assert!(matches!(result, Err(ConfigError::Syntax(_))));
    }

    #[test]
    fn unknown_keys_are_rejected() {
        let result = parse_extra("nope = 1");
        assert!(matches!(result, Err(ConfigError::Syntax(_))));
    }

    #[test]
    fn empty_tty_is_rejected() {
        let result = parse_extra("tty = \"\"");
        assert!(matches!(
            result,
            Err(ConfigError::Empty {
                field: "inverter.tty"
            })
        ));
    }

    #[test]
    fn non_positive_nominal_voltage_is_rejected() {
        for value in ["0.0", "-1.0"] {
            let result = parse_extra(&format!("nominal_voltage_v = {value}"));
            assert!(
                matches!(
                    result,
                    Err(ConfigError::NotPositive {
                        field: "inverter.nominal_voltage_v"
                    })
                ),
                "value {value} must be rejected"
            );
        }
    }

    #[test]
    fn non_positive_max_register_current_is_rejected() {
        let result = parse_extra("max_register_current_a = 0.0");
        assert!(matches!(
            result,
            Err(ConfigError::NotPositive {
                field: "inverter.max_register_current_a"
            })
        ));
    }

    #[test]
    fn non_positive_rated_powers_are_rejected() {
        let result = parse_extra("rated_charge_power_w = -1.0");
        assert!(matches!(
            result,
            Err(ConfigError::NotPositive {
                field: "inverter.rated_charge_power_w"
            })
        ));
        let result = parse_extra("rated_discharge_power_w = -1.0");
        assert!(matches!(
            result,
            Err(ConfigError::NotPositive {
                field: "inverter.rated_discharge_power_w"
            })
        ));
    }

    #[test]
    fn control_register_names_default_to_the_deye_sensors() {
        let config = parse_extra("").expect("minimal config must be valid");
        assert_eq!(
            config.inverter.charge_current_sensor,
            "Battery Max Charge current"
        );
        assert_eq!(
            config.inverter.discharge_current_sensor,
            "Battery Max Discharge current"
        );
    }

    #[test]
    fn control_register_names_accept_custom_values() {
        let config = parse_extra(
            r#"
charge_current_sensor = "Max Charge A"
discharge_current_sensor = "Max Discharge A"
"#,
        )
        .expect("custom register names must be valid");
        assert_eq!(config.inverter.charge_current_sensor, "Max Charge A");
        assert_eq!(config.inverter.discharge_current_sensor, "Max Discharge A");
    }

    #[test]
    fn empty_control_register_names_are_rejected() {
        let result = parse_extra("charge_current_sensor = \"  \"");
        assert!(matches!(
            result,
            Err(ConfigError::Empty {
                field: "inverter.charge_current_sensor"
            })
        ));
        let result = parse_extra("discharge_current_sensor = \"\"");
        assert!(matches!(
            result,
            Err(ConfigError::Empty {
                field: "inverter.discharge_current_sensor"
            })
        ));
    }

    #[test]
    fn non_positive_grid_limits_are_rejected() {
        let result = parse_extra("[grid]\nimport_limit_w = 0.0");
        assert!(matches!(
            result,
            Err(ConfigError::NotPositive {
                field: "grid.import_limit_w"
            })
        ));
        let result = parse_extra("[grid]\nexport_limit_w = -1.0");
        assert!(matches!(
            result,
            Err(ConfigError::NotPositive {
                field: "grid.export_limit_w"
            })
        ));
    }

    #[test]
    fn soc_min_must_be_below_soc_max() {
        let result = parse_extra("[soc]\nmin_pct = 96.0");
        assert!(matches!(result, Err(ConfigError::SocRange)));
    }

    #[test]
    fn soc_bounds_must_be_within_0_to_100() {
        let result = parse_extra("[soc]\nmin_pct = -5.0");
        assert!(matches!(result, Err(ConfigError::SocBounds)));
        let result = parse_extra("[soc]\nmax_pct = 150.0");
        assert!(matches!(result, Err(ConfigError::SocBounds)));
    }

    #[test]
    fn zero_soc_max_age_is_rejected() {
        let result = parse_extra("[soc]\nmax_age_s = 0");
        assert!(matches!(
            result,
            Err(ConfigError::NotPositive {
                field: "soc.max_age_s"
            })
        ));
    }

    #[test]
    fn soc_hysteresis_defaults_to_half_a_percentage_point() {
        let config = parse_extra("").expect("minimal config must be valid");
        assert_eq!(config.soc.hysteresis_pct, 0.5);
    }

    #[test]
    fn soc_hysteresis_accepts_a_custom_value() {
        let config = parse_extra("[soc]\nhysteresis_pct = 2.0").expect("must be valid");
        assert_eq!(config.soc.hysteresis_pct, 2.0);
    }

    #[test]
    fn soc_hysteresis_outside_0_to_100_is_rejected() {
        for value in ["0.0", "-0.5", "100.5", "nan"] {
            let result = parse_extra(&format!("[soc]\nhysteresis_pct = {value}"));
            assert!(
                matches!(result, Err(ConfigError::SocHysteresis)),
                "value {value} must be rejected"
            );
        }
    }

    #[test]
    fn zero_intervals_are_rejected() {
        let result = parse_extra("[control]\npolling_interval_s = 0");
        assert!(matches!(
            result,
            Err(ConfigError::NotPositive {
                field: "control.polling_interval_s"
            })
        ));
        let result = parse_extra("[control]\nplan_poll_interval_s = 0");
        assert!(matches!(
            result,
            Err(ConfigError::NotPositive {
                field: "control.plan_poll_interval_s"
            })
        ));
    }

    #[test]
    fn the_poll_fail_alarm_defaults_to_300_seconds() {
        let config = parse_extra("").expect("minimal config must be valid");
        assert_eq!(config.control.poll_fail_alarm_s, 300);
        let config = parse_extra("[control]\npoll_fail_alarm_s = 600").expect("must be valid");
        assert_eq!(config.control.poll_fail_alarm_s, 600);
    }

    #[test]
    fn a_zero_poll_fail_alarm_is_rejected() {
        let result = parse_extra("[control]\npoll_fail_alarm_s = 0");
        assert!(matches!(
            result,
            Err(ConfigError::NotPositive {
                field: "control.poll_fail_alarm_s"
            })
        ));
    }

    #[test]
    fn the_modbus_link_defaults_to_9600_baud_and_slave_1() {
        let config = parse_extra("").expect("minimal config must be valid");
        assert_eq!(config.inverter.modbus_baud, 9600);
        assert_eq!(config.inverter.modbus_slave_id, 1);
        let config = parse_extra("modbus_baud = 19200\nmodbus_slave_id = 5")
            .expect("custom link values must be valid");
        assert_eq!(config.inverter.modbus_baud, 19200);
        assert_eq!(config.inverter.modbus_slave_id, 5);
    }

    #[test]
    fn a_zero_baud_or_zero_slave_id_is_rejected() {
        let result = parse_extra("modbus_baud = 0");
        assert!(matches!(
            result,
            Err(ConfigError::NotPositive {
                field: "inverter.modbus_baud"
            })
        ));
        let result = parse_extra("modbus_slave_id = 0");
        assert!(matches!(
            result,
            Err(ConfigError::NotPositive {
                field: "inverter.modbus_slave_id"
            })
        ));
    }

    #[test]
    fn invalid_base_url_is_rejected() {
        let result = parse_extra("[eos]\nbase_url = \"not a url\"");
        assert!(matches!(result, Err(ConfigError::BaseUrl(_))));
        let result = parse_extra("[eos]\nbase_url = \"ftp://127.0.0.1:8503\"");
        assert!(matches!(result, Err(ConfigError::BaseUrl(_))));
    }

    #[test]
    fn empty_eos_keys_and_device_id_are_rejected() {
        let result = parse_extra("[eos]\ndevice_id = \"  \"");
        assert!(matches!(
            result,
            Err(ConfigError::Empty {
                field: "eos.device_id"
            })
        ));
        let result = parse_extra("[eos]\ngrid_import_key = \"\"");
        assert!(matches!(
            result,
            Err(ConfigError::Empty {
                field: "eos.grid_import_key"
            })
        ));
    }

    #[test]
    fn empty_mqtt_fields_are_rejected() {
        let result = parse_extra("[mqtt]\nbroker_url = \"\"");
        assert!(matches!(
            result,
            Err(ConfigError::Empty {
                field: "mqtt.broker_url"
            })
        ));
        let result = parse_extra("[mqtt]\ntopic_prefix = \"\"");
        assert!(matches!(
            result,
            Err(ConfigError::Empty {
                field: "mqtt.topic_prefix"
            })
        ));
    }

    #[test]
    fn missing_broker_url_is_allowed_when_mqtt_is_disabled() {
        let config = parse_extra("[mqtt]\nenabled = false\nbroker_url = \"\"")
            .expect("disabled mqtt must not require a broker url");
        assert!(!config.mqtt.enabled);
    }

    #[test]
    fn the_mqtt_discovery_defaults_match_the_reference() {
        let config = parse_extra("").expect("minimal config must be valid");
        assert!(config.mqtt.discovery_enabled);
        assert_eq!(config.mqtt.discovery_prefix, "homeassistant");
        assert!(config.mqtt.username.is_none());
        assert!(config.mqtt.password_env.is_none());
        assert!(config.mqtt.mappings.is_empty());
    }

    #[test]
    fn the_mqtt_credentials_and_mappings_parse() {
        let config = parse_extra(
            "[mqtt]\nusername = \"mqtt-user\"\npassword_env = \"MQTT_PASSWORD\"\n\
             [[mqtt.mappings]]\nregex = \"^Total\"\ndevice_class = \"energy\"\n\
             unit = \"kWh\"\nstate_class = \"total_increasing\"\n",
        )
        .expect("the credentials and the mappings must parse");
        assert_eq!(config.mqtt.username.as_deref(), Some("mqtt-user"));
        assert_eq!(config.mqtt.password_env.as_deref(), Some("MQTT_PASSWORD"));
        assert_eq!(config.mqtt.mappings.len(), 1);
        let mapping = &config.mqtt.mappings[0];
        assert_eq!(mapping.regex, "^Total");
        assert_eq!(mapping.device_class.as_deref(), Some("energy"));
        assert_eq!(mapping.unit.as_deref(), Some("kWh"));
        assert_eq!(mapping.state_class.as_deref(), Some("total_increasing"));
    }

    #[test]
    fn an_empty_username_is_rejected() {
        let result = parse_extra("[mqtt]\nusername = \"\"");
        assert!(matches!(
            result,
            Err(ConfigError::Empty {
                field: "mqtt.username"
            })
        ));
    }

    #[test]
    fn an_empty_discovery_prefix_is_rejected_only_when_discovery_is_on() {
        let result = parse_extra("[mqtt]\ndiscovery_prefix = \"\"");
        assert!(matches!(
            result,
            Err(ConfigError::Empty {
                field: "mqtt.discovery_prefix"
            })
        ));
        let config = parse_extra("[mqtt]\ndiscovery_enabled = false\ndiscovery_prefix = \"\"")
            .expect("a disabled discovery must not require a prefix");
        assert!(!config.mqtt.discovery_enabled);
    }

    #[test]
    fn an_invalid_mapping_regex_is_rejected() {
        let result = parse_extra("[mqtt]\n[[mqtt.mappings]]\nregex = \"[unclosed\"\n");
        assert!(matches!(result, Err(ConfigError::InvalidRegex { .. })));
        // A valid regex passes.
        let config = parse_extra("[mqtt]\n[[mqtt.mappings]]\nregex = \"^Total\"\n")
            .expect("a valid regex must pass");
        assert_eq!(config.mqtt.mappings.len(), 1);
    }

    #[test]
    fn soc_key_follows_the_device_id_convention() {
        let config = parse_extra("[eos]\ndevice_id = \"cellar-pack\"").expect("must be valid");
        assert_eq!(config.eos.soc_key(), "cellar-pack-soc-factor");
    }

    #[test]
    fn a_relative_device_definition_path_resolves_against_the_config_directory() {
        let dir = std::env::temp_dir().join("eos-agent-config-test");
        std::fs::create_dir_all(&dir).expect("the test dir must exist");

        // A relative path resolves against the config directory, not
        // against the working directory.
        let config_path = dir.join("config.toml");
        std::fs::write(&config_path, config_text("")).expect("the test config must write");
        let config = Config::load(&config_path).expect("the config must load");
        assert_eq!(
            config.inverter.device_definition_path,
            dir.join("assets/Sunsynk-3phase-device_definition.toml")
        );

        // An absolute path stays as it is.
        let config_path2 = dir.join("config2.toml");
        std::fs::write(
            &config_path2,
            "[inverter]\ndevice_definition_path = \"/etc/eos-agent/device_definition.toml\"\n",
        )
        .expect("the test config must write");
        let config = Config::load(&config_path2).expect("the config must load");
        assert_eq!(
            config.inverter.device_definition_path,
            PathBuf::from("/etc/eos-agent/device_definition.toml")
        );

        std::fs::remove_dir_all(&dir).ok();
    }
}
