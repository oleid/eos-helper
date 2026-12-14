//! Configuration for eos-timestral-forecast (design.md section 12).
//!
//! The program reads its own config file; the service unit names it:
//! `/etc/eos-agent/eos-timestral-forecast.toml`. The file holds only
//! a minimal structure: the `[eos]` base URL and the `[forecast]`
//! section. All unknown fields and sections are ignored. The file is
//! not shared with eos-agent: the eos-agent config parser rejects
//! unknown sections, so a `[forecast]` section in the shared
//! `config.toml` would stop eos-agent. Secrets (the InfluxDB token)
//! come from the environment (systemd `EnvironmentFile`), never from
//! this config; the database config names the environment variable
//! (`token_env`).

use std::path::{Path, PathBuf};

use chrono_tz::Tz;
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

    #[error("forecast.variant '{0}' is unknown; the known variants are m5, m28, m123, m209")]
    UnknownVariant(String),

    #[error("forecast.quantile must be within 0.0 and 1.0 (exclusive)")]
    QuantileRange,

    #[error(
        "forecast.horizon_hours must not be above {max} hours (one month of \
         hourly steps); the value is {value}"
    )]
    HorizonTooLarge { value: u32, max: u32 },

    #[error(
        "forecast.retry_interval_secs must not be above {max} seconds (the \
         worst-case run must stay below TimeoutStartSec = 900 in the \
         service unit); the value is {value}"
    )]
    RetryIntervalTooLarge { value: u64, max: u64 },

    #[error("forecast.timezone '{0}' is not 'local' and not a known IANA time zone name")]
    UnknownTimezone(String),

    #[error("eos.base_url must be an http or https URL: '{0}'")]
    BaseUrl(String),
}

/// The full configuration file. Only the fields this program reads
/// are declared; every other field and section is ignored, because
/// the file is shared with eos-agent.
#[derive(Debug, Deserialize)]
pub struct Config {
    #[serde(default)]
    pub eos: EosConfig,
    #[serde(default)]
    pub forecast: ForecastConfig,
}

/// Connection and key names for the EOS planner (the subset this
/// program reads; eos-agent owns the rest of the `[eos]` section).
#[derive(Debug, Deserialize)]
pub struct EosConfig {
    /// Base URL of the EOS REST endpoint (same semantics and default
    /// as in eos-agent).
    #[serde(default = "default_eos_base_url")]
    pub base_url: String,
}

impl Default for EosConfig {
    fn default() -> Self {
        Self {
            base_url: default_eos_base_url(),
        }
    }
}

/// The `[forecast]` section: everything the load forecast needs.
#[derive(Debug, Deserialize)]
pub struct ForecastConfig {
    /// The Timestral model variant (m5, m28, m123, or m209); the
    /// model computes over abstract steps, so any variant works on
    /// the hourly grid.
    #[serde(default = "default_variant")]
    pub variant: String,
    /// Days of history the forecast reads from the database.
    #[serde(default = "default_history_days")]
    pub history_days: u32,
    /// Length of the forecast horizon, in hours; the value must not
    /// be above [`MAX_HORIZON_HOURS`] (one month of hourly steps).
    #[serde(default = "default_horizon_hours")]
    pub horizon_hours: u32,
    /// The forecast quantile to push (the model quantile level nearest
    /// to this value).
    #[serde(default = "default_quantile")]
    pub quantile: f32,
    /// Time zone for the `time:` covariates and the payload start
    /// time: an IANA name (e.g. `Europe/Berlin`) or `local`.
    #[serde(default = "default_timezone")]
    pub timezone: String,
    /// Interval between two retry attempts inside one run, in
    /// seconds.
    #[serde(default = "default_retry_interval_secs")]
    pub retry_interval_secs: u64,
    /// Path to the database config TOML (connections, series,
    /// covariates); a relative path resolves against the directory of
    /// the config file.
    #[serde(default = "default_database_config")]
    pub database_config: PathBuf,
    /// Optional connection name inside the database config; `None`
    /// selects the pipeline default.
    #[serde(default)]
    pub connection: Option<String>,
    /// The household load series name inside the database config.
    #[serde(default = "default_target")]
    pub target: String,
    /// Covariate names: database series (e.g. `temperature`,
    /// `heating`) and time features (e.g. `time:weekday`,
    /// `time:weekend`).
    #[serde(default)]
    pub covariates: Vec<String>,
}

impl Default for ForecastConfig {
    fn default() -> Self {
        Self {
            variant: default_variant(),
            history_days: default_history_days(),
            horizon_hours: default_horizon_hours(),
            quantile: default_quantile(),
            timezone: default_timezone(),
            retry_interval_secs: default_retry_interval_secs(),
            database_config: default_database_config(),
            connection: None,
            target: default_target(),
            covariates: Vec::new(),
        }
    }
}

fn default_eos_base_url() -> String {
    "http://127.0.0.1:8503".to_string()
}
fn default_variant() -> String {
    "m5".to_string()
}
fn default_history_days() -> u32 {
    16
}
fn default_horizon_hours() -> u32 {
    72
}

/// Maximum forecast horizon: 31 days of hourly steps. Config loading
/// rejects larger values to limit memory use before the forecast starts.
const MAX_HORIZON_HOURS: u32 = 24 * 31;
fn default_quantile() -> f32 {
    0.5
}
fn default_timezone() -> String {
    "local".to_string()
}
fn default_retry_interval_secs() -> u64 {
    60
}

/// The largest valid retry interval, in seconds. The waits stand
/// between the attempts, so one run waits at most (3 − 1) + (5 − 1)
/// = 6 intervals (compute and push caps, runner.rs). Worst-case work
/// time: 3 compute attempts × 120 s + 5 push attempts × 30 s push
/// timeout = 510 s. With 60 s: 6 × 60 + 510 = 870 s, safely below
/// `TimeoutStartSec` = 900 in the service unit. The 120 s compute
/// time is an assumption: the program has no per-attempt compute
/// timeout; a slower compute runs until the start timeout ends it.
/// A larger interval would let a worst-case run die by the start
/// timeout (SIGTERM) instead of a clean error exit.
const MAX_RETRY_INTERVAL_SECS: u64 = 60;
fn default_database_config() -> PathBuf {
    PathBuf::from("forecast-db-config.toml")
}
fn default_target() -> String {
    "verbrauch".to_string()
}

impl Config {
    /// Read a config file, parse it, resolve the relative database
    /// config path, and validate it.
    pub fn load(path: &Path) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path).map_err(|e| ConfigError::Read {
            path: path.display().to_string(),
            reason: e.to_string(),
        })?;
        let mut config = Self::parse_str(&text)?;
        config.resolve_database_config(path);
        Ok(config)
    }

    /// Parse config text and validate it. The database config path is
    /// not resolved here (the file path is unknown); `load` does it.
    pub fn parse_str(text: &str) -> Result<Self, ConfigError> {
        let config: Config = toml::from_str(text)?;
        config.validate()?;
        Ok(config)
    }

    /// A relative `database_config` path resolves against the
    /// directory of the config file; an absolute
    /// path stays as it is.
    fn resolve_database_config(&mut self, config_path: &Path) {
        if self.forecast.database_config.is_relative() {
            if let Some(dir) = config_path.parent() {
                self.forecast.database_config = dir.join(&self.forecast.database_config);
            }
        }
    }

    /// Check all values. The first problem ends the check.
    fn validate(&self) -> Result<(), ConfigError> {
        validate_url(&self.eos.base_url)?;
        let forecast = &self.forecast;
        // The variant parser is the single source of truth for the
        // known variants (the forecast resolution uses the same one).
        if crate::pipeline::parse_variant(&forecast.variant).is_none() {
            return Err(ConfigError::UnknownVariant(forecast.variant.clone()));
        }
        if forecast.history_days == 0 {
            return Err(ConfigError::NotPositive {
                field: "forecast.history_days",
            });
        }
        if forecast.horizon_hours == 0 {
            return Err(ConfigError::NotPositive {
                field: "forecast.horizon_hours",
            });
        }
        if forecast.horizon_hours > MAX_HORIZON_HOURS {
            return Err(ConfigError::HorizonTooLarge {
                value: forecast.horizon_hours,
                max: MAX_HORIZON_HOURS,
            });
        }
        if !(forecast.quantile > 0.0 && forecast.quantile < 1.0) {
            return Err(ConfigError::QuantileRange);
        }
        validate_timezone(&forecast.timezone)?;
        if forecast.retry_interval_secs == 0 {
            return Err(ConfigError::NotPositive {
                field: "forecast.retry_interval_secs",
            });
        }
        if forecast.retry_interval_secs > MAX_RETRY_INTERVAL_SECS {
            return Err(ConfigError::RetryIntervalTooLarge {
                value: forecast.retry_interval_secs,
                max: MAX_RETRY_INTERVAL_SECS,
            });
        }
        if forecast.database_config.as_os_str().is_empty() {
            return Err(ConfigError::Empty {
                field: "forecast.database_config",
            });
        }
        if forecast.target.trim().is_empty() {
            return Err(ConfigError::Empty {
                field: "forecast.target",
            });
        }
        if let Some(connection) = &forecast.connection {
            if connection.trim().is_empty() {
                return Err(ConfigError::Empty {
                    field: "forecast.connection",
                });
            }
        }
        for name in &forecast.covariates {
            if name.trim().is_empty() {
                return Err(ConfigError::Empty {
                    field: "forecast.covariates",
                });
            }
        }
        Ok(())
    }
}

fn validate_url(base_url: &str) -> Result<(), ConfigError> {
    let url = url::Url::parse(base_url).map_err(|_| ConfigError::BaseUrl(base_url.to_string()))?;
    if !matches!(url.scheme(), "http" | "https") {
        return Err(ConfigError::BaseUrl(base_url.to_string()));
    }
    Ok(())
}

fn validate_timezone(timezone: &str) -> Result<(), ConfigError> {
    if timezone == "local" {
        return Ok(());
    }
    timezone
        .parse::<Tz>()
        .map(|_: Tz| ())
        .map_err(|_| ConfigError::UnknownTimezone(timezone.to_string()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_minimal_config_uses_the_documented_defaults() {
        let config = Config::parse_str("").expect("an empty config must be valid");
        assert_eq!(config.eos.base_url, "http://127.0.0.1:8503");
        assert_eq!(config.forecast.variant, "m5");
        assert_eq!(config.forecast.history_days, 16);
        assert_eq!(config.forecast.horizon_hours, 72);
        assert_eq!(config.forecast.quantile, 0.5);
        assert_eq!(config.forecast.timezone, "local");
        assert_eq!(config.forecast.retry_interval_secs, 60);
        assert_eq!(
            config.forecast.database_config,
            PathBuf::from("forecast-db-config.toml")
        );
        assert_eq!(config.forecast.connection, None);
        assert_eq!(config.forecast.target, "verbrauch");
        assert!(config.forecast.covariates.is_empty());
    }

    #[test]
    fn the_full_forecast_section_parses() {
        let config = Config::parse_str(
            r#"
[eos]
base_url = "http://eos.local:8503"

[forecast]
variant = "m209"
history_days = 30
horizon_hours = 48
quantile = 0.9
timezone = "Europe/Berlin"
retry_interval_secs = 30
database_config = "/etc/eos-agent/forecast-db-config.toml"
connection = "influx"
target = "load"
covariates = ["temperature", "heating", "time:weekday", "time:weekend"]
"#,
        )
        .expect("the full section must be valid");
        assert_eq!(config.eos.base_url, "http://eos.local:8503");
        assert_eq!(config.forecast.variant, "m209");
        assert_eq!(config.forecast.history_days, 30);
        assert_eq!(config.forecast.horizon_hours, 48);
        assert_eq!(config.forecast.quantile, 0.9);
        assert_eq!(config.forecast.timezone, "Europe/Berlin");
        assert_eq!(config.forecast.retry_interval_secs, 30);
        assert_eq!(
            config.forecast.database_config,
            PathBuf::from("/etc/eos-agent/forecast-db-config.toml")
        );
        assert_eq!(config.forecast.connection.as_deref(), Some("influx"));
        assert_eq!(config.forecast.target, "load");
        assert_eq!(
            config.forecast.covariates,
            vec!["temperature", "heating", "time:weekday", "time:weekend"]
        );
    }

    #[test]
    fn unknown_fields_and_sections_are_ignored() {
        // The config file is shared with eos-agent: every other field
        // must parse without an error.
        let config = Config::parse_str(
            r#"
[inverter]
tty = "/dev/ttyACM0"
device_definition_path = "assets/Sunsynk-3phase-device_definition.toml"
nominal_voltage_v = 307.2
read_only = true

[eos]
base_url = "http://127.0.0.1:8503"
grid_import_key = "eos-grid-import"
device_id = "battery1"
unknown_future_key = 42

[mqtt]
enabled = false

[forecast]
target = "verbrauch"
"#,
        )
        .expect("unknown fields must be ignored");
        assert_eq!(config.eos.base_url, "http://127.0.0.1:8503");
        assert_eq!(config.forecast.target, "verbrauch");
    }

    #[test]
    fn a_relative_database_config_resolves_against_the_config_directory() -> anyhow::Result<()> {
        // A unique temp dir per test run (the tempfile crate) and no
        // fixed path: two test runs at the same time cannot collide.
        // Every fallible step propagates with `?`, including the
        // cleanup.
        let dir = tempfile::tempdir()?;
        let config_path = dir.path().join("config.toml");
        std::fs::write(
            &config_path,
            "[forecast]\ndatabase_config = \"forecast-db-config.toml\"\n",
        )?;
        let config = Config::load(&config_path)?;
        assert_eq!(
            config.forecast.database_config,
            dir.path().join("forecast-db-config.toml")
        );

        // An absolute path stays as it is.
        let config_path2 = dir.path().join("config2.toml");
        std::fs::write(
            &config_path2,
            "[forecast]\ndatabase_config = \"/etc/eos-agent/forecast-db-config.toml\"\n",
        )?;
        let config = Config::load(&config_path2)?;
        assert_eq!(
            config.forecast.database_config,
            PathBuf::from("/etc/eos-agent/forecast-db-config.toml")
        );
        dir.close()?;
        Ok(())
    }

    #[test]
    fn an_unknown_variant_is_rejected() {
        let result = Config::parse_str("[forecast]\nvariant = \"m7\"");
        assert!(matches!(result, Err(ConfigError::UnknownVariant(_))));
    }

    #[test]
    fn a_non_positive_number_is_rejected() {
        for text in [
            "[forecast]\nhistory_days = 0",
            "[forecast]\nhorizon_hours = 0",
            "[forecast]\nretry_interval_secs = 0",
        ] {
            assert!(
                matches!(
                    Config::parse_str(text),
                    Err(ConfigError::NotPositive { .. })
                ),
                "{text} must be rejected"
            );
        }
    }

    #[test]
    fn the_retry_interval_cap_is_enforced() {
        // Boundary: the cap value itself passes.
        let config = Config::parse_str(&format!(
            "[forecast]\nretry_interval_secs = {MAX_RETRY_INTERVAL_SECS}"
        ))
        .expect("the cap value must be valid");
        assert_eq!(config.forecast.retry_interval_secs, MAX_RETRY_INTERVAL_SECS);
        // One second above the cap fails with a clear error.
        let result = Config::parse_str(&format!(
            "[forecast]\nretry_interval_secs = {}",
            MAX_RETRY_INTERVAL_SECS + 1
        ));
        assert!(
            matches!(
                result,
                Err(ConfigError::RetryIntervalTooLarge {
                    max: MAX_RETRY_INTERVAL_SECS,
                    ..
                })
            ),
            "a value above the cap must fail with RetryIntervalTooLarge"
        );
    }

    #[test]
    fn a_horizon_above_the_maximum_is_rejected() {
        // An absurd horizon (an operator error) must fail at config
        // load, before any large allocation in the forecast run.
        for value in [745_u32, 100_000, u32::MAX] {
            let result = Config::parse_str(&format!("[forecast]\nhorizon_hours = {value}"));
            assert!(
                matches!(result, Err(ConfigError::HorizonTooLarge { .. })),
                "horizon_hours = {value} must be rejected"
            );
        }
        let config = Config::parse_str("[forecast]\nhorizon_hours = 744")
            .expect("744 hours (one month) must be valid");
        assert_eq!(config.forecast.horizon_hours, 744);
    }

    #[test]
    fn a_quantile_outside_0_to_1_is_rejected() {
        for value in ["0.0", "1.0", "-0.5"] {
            let result = Config::parse_str(&format!("[forecast]\nquantile = {value}"));
            assert!(
                matches!(result, Err(ConfigError::QuantileRange)),
                "quantile {value} must be rejected"
            );
        }
    }

    #[test]
    fn an_unknown_timezone_is_rejected() {
        let result = Config::parse_str("[forecast]\ntimezone = \"Mars/Olympus\"");
        assert!(matches!(result, Err(ConfigError::UnknownTimezone(_))));
        // 'local' and an IANA name are valid.
        assert!(Config::parse_str("[forecast]\ntimezone = \"local\"").is_ok());
        assert!(Config::parse_str("[forecast]\ntimezone = \"Europe/Berlin\"").is_ok());
    }

    #[test]
    fn an_invalid_base_url_is_rejected() {
        assert!(Config::parse_str("[eos]\nbase_url = \"not a url\"").is_err());
        assert!(Config::parse_str("[eos]\nbase_url = \"ftp://127.0.0.1:8503\"").is_err());
    }

    #[test]
    fn empty_names_are_rejected() {
        assert!(matches!(
            Config::parse_str("[forecast]\ntarget = \"  \""),
            Err(ConfigError::Empty {
                field: "forecast.target"
            })
        ));
        assert!(matches!(
            Config::parse_str("[forecast]\ncovariates = [\"\"]"),
            Err(ConfigError::Empty {
                field: "forecast.covariates"
            })
        ));
        assert!(matches!(
            Config::parse_str("[forecast]\nconnection = \"\""),
            Err(ConfigError::Empty {
                field: "forecast.connection"
            })
        ));
    }

    #[test]
    fn invalid_syntax_is_rejected() {
        assert!(matches!(
            Config::parse_str("this is not toml ["),
            Err(ConfigError::Syntax(_))
        ));
    }

    #[test]
    fn the_example_config_parses() {
        let text = include_str!("../../examples/config/eos-timestral-forecast.toml");
        let config = Config::parse_str(text).expect("the example config must be valid");
        assert_eq!(config.forecast.variant, "m5");
        assert!(!config.forecast.covariates.is_empty());
    }
}
