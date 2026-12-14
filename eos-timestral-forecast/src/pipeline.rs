//! The Timestral load forecast: pipeline config, quantile select,
//! hourly values, and the EOS payload (design.md section 12).
//!
//! The forecast runs on **hourly steps**. The model computes over
//! abstract steps (the checkpoint has no resolution metadata), the
//! forecast-pipeline is step-generic, and the EOS import contract
//! wants hourly mean power values. A 1 h step therefore needs no
//! post-aggregation in this binary and runs inference about 5×
//! faster than a 15-min step. The pipeline rasterises the history
//! onto the hourly grid (TimeWeightedMean aggregation). The history
//! end (`source.to`) is the first forecast timestamp (the current
//! time floored to the full hour).

use std::num::NonZeroUsize;
use std::path::PathBuf;

use chrono::{DateTime, FixedOffset, SecondsFormat, TimeDelta, Timelike, Utc};
use chrono_tz::Tz;
use forecast_pipeline::{
    forecast_live, parse_series_arg, Aggregation, ForecastBackend,
    ForecastConfig as PipelineConfig, HorizonSpec, SourceOptions, TimestralVariant,
};
use serde::Serialize;
use thiserror::Error;

use crate::config::Config;

const SECONDS_PER_DAY: i64 = 24 * 60 * 60;

/// All errors of the forecast computation.
#[derive(Debug, Error)]
pub enum PipelineError {
    #[error("forecast.variant '{0}' is unknown; the known variants are m5, m28, m123, m209")]
    UnknownVariant(String),

    #[error("series '{0}' is not a valid series argument: {1}")]
    InvalidSeries(String, String),

    #[error("the forecast start is outside the supported timestamp range")]
    TimestampRange,

    #[error("forecast.horizon_hours '{hours}' is not a valid horizon; it must be at least 1")]
    InvalidHorizon { hours: u32 },

    #[error("the model returns no quantiles; a quantile forecast is required")]
    NoQuantiles,

    #[error("the model returned an unexpected forecast shape {0:?}; expected (1, 1, {1}, n)")]
    UnexpectedShape((usize, usize, usize, usize), usize),

    #[error("the model input horizon is {model} steps; the forecast requires {expected} steps")]
    HorizonMismatch { model: usize, expected: usize },

    #[error("forecast.timezone '{0}' is not 'local' and not a known IANA time zone name")]
    UnknownTimezone(String),

    #[error("the model returned a non-finite load value")]
    NonFiniteValue,

    #[error("the model returned a negative load value: {0}")]
    NegativeValue(f32),

    /// The forecast library (forecast-pipeline) failed. The library
    /// reports failures as anyhow errors and has no error type of its
    /// own; this variant keeps one error type at the pipeline boundary.
    #[error("the forecast failed: {0}")]
    Forecast(#[from] anyhow::Error),
}

/// Parse a Timestral variant name (`m5`, `m28`, `m123`, or `m209`).
/// One parser for the whole crate: the config validation and the
/// forecast resolution both use it, so the variant list has a single
/// source of truth.
pub fn parse_variant(name: &str) -> Option<TimestralVariant> {
    match name {
        "m5" => Some(TimestralVariant::M5),
        "m28" => Some(TimestralVariant::M28),
        "m123" => Some(TimestralVariant::M123),
        "m209" => Some(TimestralVariant::M209),
        _ => None,
    }
}

/// The time zone of the forecast run: `local` (the system zone) or a named
/// IANA zone.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Zone {
    /// The system time zone.
    Local,
    /// A named IANA time zone.
    Named(Tz),
}

impl Zone {
    /// Parse a zone name: `local` selects the system zone; every
    /// other name must be a known IANA name.
    pub fn parse(name: &str) -> Result<Self, String> {
        if name == "local" {
            return Ok(Self::Local);
        }
        name.parse::<Tz>()
            .map(Self::Named)
            .map_err(|_| format!("'{name}' is not 'local' and not a known IANA time zone"))
    }

    /// The current time in this zone.
    pub fn now(&self) -> DateTime<FixedOffset> {
        self.as_fixed_offset(Utc::now())
    }

    /// A UTC time as a `DateTime<FixedOffset>` in this zone (the
    /// offset belongs to the instant, not the wall clock; hour
    /// boundaries are computed on the wall clock of the returned
    /// value).
    pub fn as_fixed_offset(&self, utc: DateTime<Utc>) -> DateTime<FixedOffset> {
        match self {
            Self::Local => utc.with_timezone(&chrono::Local).fixed_offset(),
            Self::Named(tz) => utc.with_timezone(tz).fixed_offset(),
        }
    }
}

/// The current time floored to the full hour in the zone domain: the
/// start of the forecast series, the first forecast timestamp, and
/// the payload `start_datetime`.
///
/// The series starts at the **running hour**, not the next hour: EOS
/// plans from `floor(run time, slot)` and demands gap-free coverage
/// from that slot (design.md section 12), so a series that starts one
/// hour later would leave the running slot without a value.
///
/// The floor is computed in the **zone domain**: convert to the
/// zone's local wall clock, floor to the hour, resolve the wall clock
/// back to an instant. The fixed-offset arithmetic alone would drift
/// at a DST transition (the offset changes inside the hour grid), so
/// the zone-aware path is the robust one.
pub fn current_hour_start(
    zone: &Zone,
    now: DateTime<FixedOffset>,
) -> Result<DateTime<FixedOffset>, PipelineError> {
    match zone {
        Zone::Local => current_hour_in_zone(&chrono::Local, now).map(|local| local.fixed_offset()),
        Zone::Named(tz) => current_hour_in_zone(tz, now).map(|local| local.fixed_offset()),
    }
}

/// The floored hour in the zone domain: take the local wall clock of
/// `now`, floor it to the hour, and resolve the wall clock back to an
/// instant. The fall-back fold makes the floored wall clock
/// ambiguous (02:00 occurs twice); the **earliest** resolution wins:
/// it is guaranteed to be at or before `now`, so the running hour
/// stays covered.
///
/// A zone with a **sub-hour DST shift** breaks the floor: Australia/
/// Lord_Howe moves the wall clock by 30 minutes (the offset goes from
/// +10:30 to +11:00), so on the change day the wall clock 02:00 to
/// 02:29 does not exist, and the floor of a later time falls into the
/// gap. The fallback walks back hour by hour to the **last valid hour
/// boundary** at or before `now` (Lord Howe: 01:00), so the run never
/// fails over a 30-minute window. Zones with a whole-hour shift (for
/// example Europe/Berlin and UTC) never reach the fallback: their
/// floored wall clock always resolves.
fn current_hour_in_zone<Tz: chrono::TimeZone>(
    tz: &Tz,
    now: DateTime<FixedOffset>,
) -> Result<DateTime<Tz>, PipelineError> {
    let wall = now.with_timezone(tz).naive_local();
    let floored = wall
        .with_minute(0)
        .and_then(|value| value.with_second(0))
        .and_then(|value| value.with_nanosecond(0))
        .ok_or(PipelineError::TimestampRange)?;
    match resolve_hour_boundary(tz, &floored) {
        Some(instant) => Ok(instant),
        // No hour boundary resolves within three hours of the floor.
        None => Err(PipelineError::TimestampRange),
    }
}

/// Resolve a floored wall clock to an instant. `Single` and
/// `Ambiguous` (earliest wins) resolve directly; `None` (a sub-hour
/// DST gap) walks back to the previous hour boundaries, up to three
/// hours: the last valid hour boundary at or before `now` is the
/// forecast start, and the running hour stays covered.
fn resolve_hour_boundary<Tz: chrono::TimeZone>(
    tz: &Tz,
    floored: &chrono::NaiveDateTime,
) -> Option<DateTime<Tz>> {
    for hours_back in 0..=3 {
        // An overflow (a date near the NaiveDateTime minimum) skips
        // the step; a valid floor never overflows within three hours.
        let Some(candidate) = floored.checked_sub_signed(TimeDelta::hours(hours_back as i64))
        else {
            continue;
        };
        match tz.from_local_datetime(&candidate) {
            chrono::LocalResult::Single(instant) => return Some(instant),
            chrono::LocalResult::Ambiguous(earliest, _latest) => return Some(earliest),
            chrono::LocalResult::None => continue,
        }
    }
    None
}

/// The index of the model quantile level nearest to `wanted`. The
/// selection is deterministic: on an exact tie the lower level wins.
/// An empty level list is an error (the model must deliver quantiles).
pub fn select_quantile_level(levels: &[f32], wanted: f32) -> Result<usize, PipelineError> {
    let mut best: Option<(f32, f32, usize)> = None;
    for (index, &level) in levels.iter().enumerate() {
        let distance = (level - wanted).abs();
        let better = match best {
            Some((best_distance, best_level, _)) => {
                distance < best_distance || (distance == best_distance && level < best_level)
            }
            None => true,
        };
        if better {
            best = Some((distance, level, index));
        }
    }
    best.map(|(_, _, index)| index)
        .ok_or(PipelineError::NoQuantiles)
}

/// Check hourly load values and convert them to the payload values.
/// Reject non-finite and negative values; zero is valid. Values pass
/// through unchanged (one value per hour, in watts).
fn check_values(values: &[f32]) -> Result<Vec<f64>, PipelineError> {
    for &value in values {
        if !value.is_finite() {
            return Err(PipelineError::NonFiniteValue);
        }
        if value < 0.0 {
            return Err(PipelineError::NegativeValue(value));
        }
    }
    Ok(values.iter().map(|value| f64::from(*value)).collect())
}

/// The EOS payload of one load forecast push (design.md section 12):
/// `start_datetime` is the first full hour, `interval` is the hourly
/// step, and `loadforecast_power_w` holds the hourly watts.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct LoadForecastPayload {
    /// The first forecast hour, as RFC 3339 **with an explicit offset**
    /// (e.g. `2026-12-13T12:00:00+01:00`). The explicit offset keeps
    /// the instant exact: EOS parses a naive string in the host
    /// container's local time, which would shift the start when the
    /// container time zone differs from `forecast.timezone` or when a
    /// DST boundary falls inside the series.
    pub start_datetime: String,
    /// The step of the values: always `1 hour`.
    pub interval: String,
    /// The hourly load values in watts (mean power over each hour).
    pub loadforecast_power_w: Vec<f64>,
}

/// Build the payload from the forecast start and the hourly values.
pub fn build_payload(start: DateTime<FixedOffset>, values: Vec<f64>) -> LoadForecastPayload {
    LoadForecastPayload {
        start_datetime: start.to_rfc3339_opts(SecondsFormat::Secs, true),
        interval: "1 hour".to_string(),
        loadforecast_power_w: values,
    }
}

/// One configured load forecast: everything the pipeline config needs,
/// resolved once at startup.
#[derive(Debug, Clone)]
pub struct LoadForecast {
    variant: TimestralVariant,
    database_config: PathBuf,
    connection: Option<String>,
    target: String,
    covariates: Vec<String>,
    history_days: u32,
    horizon_steps: usize,
    quantile: f32,
    timezone: String,
    zone: Zone,
}

impl LoadForecast {
    /// Resolve the forecast from the config (the `[forecast]` section).
    pub fn from_config(config: &Config) -> Result<Self, PipelineError> {
        let forecast = &config.forecast;
        let zone = Zone::parse(&forecast.timezone).map_err(PipelineError::UnknownTimezone)?;
        let variant = parse_variant(&forecast.variant)
            .ok_or_else(|| PipelineError::UnknownVariant(forecast.variant.clone()))?;
        // The horizon check names its own fault: a bad horizon is
        // not a timestamp problem (TimestampRange stays for the
        // real timestamp conversions).
        let horizon_steps = usize::try_from(forecast.horizon_hours)
            .ok()
            .filter(|steps| *steps != 0)
            .ok_or(PipelineError::InvalidHorizon {
                hours: forecast.horizon_hours,
            })?;
        Ok(Self {
            variant,
            database_config: forecast.database_config.clone(),
            connection: forecast.connection.clone(),
            target: forecast.target.clone(),
            covariates: forecast.covariates.clone(),
            history_days: forecast.history_days,
            horizon_steps,
            quantile: forecast.quantile,
            timezone: forecast.timezone.clone(),
            zone,
        })
    }

    /// The time zone of the run: the single source of truth for the
    /// zone (the `forecast.timezone` config value, parsed once in
    /// `from_config`). Callers must not parse the zone again.
    pub fn zone(&self) -> Zone {
        self.zone
    }

    /// The number of hourly push values per run (one value per hour).
    pub fn hourly_values(&self) -> usize {
        self.horizon_steps
    }

    /// The pipeline config for one run that starts at `start` (the
    /// exclusive history end and the first forecast timestamp; `start`
    /// is the current time floored to the hour, so it lies in the
    /// past — the history window ends exactly where the forecast
    /// begins). Pure: tests inspect the config without touching the
    /// database.
    pub fn pipeline_config(
        &self,
        start: DateTime<FixedOffset>,
    ) -> Result<PipelineConfig, PipelineError> {
        // The horizon check names its own fault: a zero step count is
        // a horizon problem, not a timestamp problem. from_config
        // rejects a zero horizon already; the guard keeps the path
        // total.
        let hours = u32::try_from(self.horizon_steps).unwrap_or(u32::MAX);
        let horizon =
            NonZeroUsize::new(self.horizon_steps).ok_or(PipelineError::InvalidHorizon { hours })?;
        let history_seconds = i64::from(self.history_days)
            .checked_mul(SECONDS_PER_DAY)
            .ok_or(PipelineError::TimestampRange)?;
        let history_start = start
            .checked_sub_signed(TimeDelta::seconds(history_seconds))
            .ok_or(PipelineError::TimestampRange)?;
        let from = timestamp_rfc3339(history_start.timestamp())?;
        let to = timestamp_rfc3339(start.timestamp())?;

        let values = vec![parse_series(&self.target)?];
        let covariates = self
            .covariates
            .iter()
            .map(|name| parse_series(name))
            .collect::<Result<Vec<_>, _>>()?;
        // Time features are generated inside the pipeline; the
        // pipeline copies every `time:` entry to the known-covariate
        // side by itself. The time zone matters only when time
        // features are configured.
        let uses_time_features = self.covariates.iter().any(|name| name.starts_with("time:"));

        Ok(PipelineConfig {
            input: None,
            horizon: HorizonSpec::Steps(horizon),
            headers: false,
            model_dir: None,
            variant: Some(self.variant),
            backend: Some(ForecastBackend::Cpu),
            aggregation: Aggregation::TimeWeightedMean,
            values,
            covariates,
            known_covariates: Vec::new(),
            data_sources: forecast_pipeline::SeriesSourceMap::new(),
            source: SourceOptions {
                config_path: Some(self.database_config.clone()),
                connection: self.connection.clone(),
                time_column: Some("time".into()),
                value_column: Some("value".into()),
                from: Some(from),
                to: Some(to),
                step: Some("1h".into()),
                timezone: uses_time_features.then(|| self.timezone.clone()),
                fill: None,
                max_fill_gap: None,
            },
        })
    }

    /// One full forecast run (blocking; the caller runs it on a
    /// blocking worker): compute the forecast, select the configured
    /// quantile, and build the payload from the hourly model values.
    pub fn run(&self, now: DateTime<FixedOffset>) -> Result<LoadForecastPayload, PipelineError> {
        let start = current_hour_start(&self.zone, now)?;
        let config = self.pipeline_config(start)?;
        let output = forecast_live(config)?;

        let shape = output.forecast.shape();
        validate_output(shape, output.inputs.horizon_steps, self.horizon_steps)?;

        let level = select_quantile_level(output.forecast.quantile_levels(), self.quantile)?;
        // Read the selected quantile straight from the flat (B, V, H,
        // Q) buffer; `Forecast::get` is total (it returns `None` for
        // out-of-range indices, which the validation above excludes).
        // One step is one hour, so one read is one payload value.
        let mut values = Vec::with_capacity(self.horizon_steps);
        for step in 0..self.horizon_steps {
            let value = output
                .forecast
                .get(0, 0, step, level)
                .ok_or(PipelineError::UnexpectedShape(shape, self.horizon_steps))?;
            values.push(value);
        }

        let hourly = check_values(&values)?;
        Ok(build_payload(start, hourly))
    }
}

/// Validate the model output shape and input horizon before reading
/// values. This pure check has a unit test that needs no model run.
fn validate_output(
    shape: (usize, usize, usize, usize),
    input_horizon_steps: usize,
    expected_steps: usize,
) -> Result<(), PipelineError> {
    let (batch, variates, steps, levels) = shape;
    if batch != 1 || variates != 1 || steps != expected_steps || levels == 0 {
        return Err(PipelineError::UnexpectedShape(shape, expected_steps));
    }
    if input_horizon_steps != expected_steps {
        return Err(PipelineError::HorizonMismatch {
            model: input_horizon_steps,
            expected: expected_steps,
        });
    }
    Ok(())
}

fn parse_series(name: &str) -> Result<forecast_pipeline::SeriesArg, PipelineError> {
    parse_series_arg(name).map_err(|error| PipelineError::InvalidSeries(name.to_string(), error))
}

fn timestamp_rfc3339(timestamp: i64) -> Result<String, PipelineError> {
    DateTime::<Utc>::from_timestamp(timestamp, 0)
        .map(|timestamp| timestamp.to_rfc3339_opts(SecondsFormat::Secs, true))
        .ok_or(PipelineError::TimestampRange)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::ForecastConfig;

    fn forecast(config: ForecastConfig) -> LoadForecast {
        LoadForecast::from_config(&Config {
            eos: Default::default(),
            forecast: config,
        })
        .expect("the default forecast config must resolve")
    }

    fn utc(timestamp: i64) -> DateTime<FixedOffset> {
        DateTime::<Utc>::from_timestamp(timestamp, 0)
            .expect("the test timestamp must be valid")
            .fixed_offset()
    }

    #[test]
    fn the_current_hour_floors_now() {
        // UTC so the test does not depend on the host time zone.
        let zone = Zone::Named(Tz::UTC);
        // 10:30 -> the running hour 10:00.
        let now = utc(10 * 3600 + 30 * 60);
        assert_eq!(
            current_hour_start(&zone, now).expect("must work"),
            utc(10 * 3600)
        );
        // On the hour boundary the running hour is that hour.
        let now = utc(11 * 3600);
        assert_eq!(
            current_hour_start(&zone, now).expect("must work"),
            utc(11 * 3600)
        );
        // 10:59:59 -> still the running hour 10:00.
        let now = utc(10 * 3600) + TimeDelta::seconds(59);
        assert_eq!(
            current_hour_start(&zone, now).expect("must work"),
            utc(10 * 3600)
        );
        // The floor is never after now (the running hour stays covered).
        assert!(current_hour_start(&zone, utc(0)).expect("must work") <= utc(0));
    }

    #[test]
    fn the_current_hour_is_correct_across_a_dst_transition() {
        use chrono::{NaiveDate, TimeZone};
        let berlin = Zone::Named(Tz::Europe__Berlin);

        // A normal summer day: 10:30 CEST -> the running hour 10:00
        // CEST (30 minutes before now).
        let now = Tz::Europe__Berlin
            .with_ymd_and_hms(2024, 6, 15, 10, 30, 0)
            .single()
            .expect("a unique local time");
        let start = current_hour_start(&berlin, now.fixed_offset()).expect("must work");
        assert_eq!(start.timestamp(), now.timestamp() - 30 * 60);
        assert_eq!(
            start.format("%Y-%m-%d %H:%M:%S %z").to_string(),
            "2024-06-15 10:00:00 +0200"
        );

        // Spring-forward day (2024-03-31), the hour before the gap:
        // 01:30 CET -> the running hour 01:00 CET. The current wall
        // clock never lies in the gap, so the floor always resolves.
        let now = Tz::Europe__Berlin
            .with_ymd_and_hms(2024, 3, 31, 1, 30, 0)
            .single()
            .expect("a unique local time");
        let start = current_hour_start(&berlin, now.fixed_offset()).expect("must work");
        assert_eq!(
            start.format("%Y-%m-%d %H:%M:%S %z").to_string(),
            "2024-03-31 01:00:00 +0100"
        );
        assert_eq!(
            start.timestamp(),
            now.timestamp() - 30 * 60,
            "01:30 CET is 00:30 UTC; the floor is 00:00 UTC"
        );

        // Exactly at the spring-forward transition: now is
        // 2024-03-31T01:00:00Z = 03:00 CEST. The floor 03:00 resolves
        // to the single instant, so the start equals now.
        let now = DateTime::parse_from_rfc3339("2024-03-31T01:00:00Z")
            .expect("a valid instant")
            .fixed_offset();
        let start = current_hour_start(&berlin, now).expect("must work");
        assert_eq!(
            start.timestamp(),
            DateTime::parse_from_rfc3339("2024-03-31T01:00:00Z")
                .expect("a valid instant")
                .timestamp(),
            "at the transition the running hour is the transition instant"
        );

        // Fall-back day (2024-10-27), first pass: 02:30 CEST
        // (00:30 UTC). The floor 02:00 is ambiguous (it occurs as
        // 02:00 CEST and 02:00 CET); the earliest resolution wins:
        // 00:00 UTC, which is at or before now.
        let naive = NaiveDate::from_ymd_opt(2024, 10, 27)
            .expect("a valid date")
            .and_hms_opt(2, 30, 0)
            .expect("a valid time");
        let now = Tz::Europe__Berlin
            .from_local_datetime(&naive)
            .earliest()
            .expect("the ambiguous time has a first pass");
        assert_eq!(
            now.format("%z").to_string(),
            "+0200",
            "the test must start on the first pass (CEST)"
        );
        let start = current_hour_start(&berlin, now.fixed_offset()).expect("must work");
        assert_eq!(
            start.timestamp(),
            now.timestamp() - 30 * 60,
            "the earliest 02:00 is 00:00 UTC"
        );

        // Fall-back day, second pass: 02:30 CET (01:30 UTC). The
        // earliest resolution of the ambiguous floor 02:00 is 00:00
        // UTC, which is still at or before now, so the running hour
        // stays covered.
        let now = Tz::Europe__Berlin
            .from_local_datetime(&naive)
            .latest()
            .expect("the ambiguous time has a second pass");
        assert_eq!(
            now.format("%z").to_string(),
            "+0100",
            "the test must start on the second pass (CET)"
        );
        let start = current_hour_start(&berlin, now.fixed_offset()).expect("must work");
        assert!(
            start.timestamp() <= now.timestamp(),
            "the start must not be after now"
        );
        assert_eq!(start.timestamp(), now.timestamp() - 90 * 60);
    }

    #[test]
    fn the_current_hour_floors_in_a_sub_hour_dst_zone() {
        use chrono::TimeZone;
        // Australia/Lord_Howe shifts the wall clock by 30 minutes at
        // DST start (the offset goes from +10:30 to +11:00): on
        // 2026-10-04 the wall clock 02:00 to 02:29 does not exist.
        // The floor of a time in that window must fall back to the
        // last valid hour boundary instead of failing (a failure
        // would repeat the run every retry interval until the
        // effect passes). Europe/Berlin and UTC shift by whole
        // hours, so they never hit this path.
        let zone = Zone::Named(Tz::Australia__Lord_Howe);
        // 02:45 exists after the jump: the running hour falls back
        // to 01:00, the last hour boundary before the gap.
        let now = Tz::Australia__Lord_Howe
            .with_ymd_and_hms(2026, 10, 4, 2, 45, 0)
            .single()
            .expect("02:45 exists after the jump");
        let start = current_hour_start(&zone, now.fixed_offset()).expect("must work");
        assert_eq!(
            start.format("%Y-%m-%d %H:%M:%S %z").to_string(),
            "2026-10-04 01:00:00 +1030"
        );
        assert!(
            start.timestamp() <= now.timestamp(),
            "the start is never after now"
        );
        // A normal time of the same day floors to its own hour.
        let now = Tz::Australia__Lord_Howe
            .with_ymd_and_hms(2026, 10, 4, 5, 10, 0)
            .single()
            .expect("05:10 exists");
        let start = current_hour_start(&zone, now.fixed_offset()).expect("must work");
        assert_eq!(
            start.format("%Y-%m-%d %H:%M:%S %z").to_string(),
            "2026-10-04 05:00:00 +1100"
        );
    }

    #[test]
    fn a_zero_horizon_in_the_pipeline_config_is_a_horizon_error() {
        // The pipeline config re-checks the horizon: a zero step
        // count is a horizon fault, not a timestamp fault (the log
        // names the real fault).
        let load = LoadForecast {
            variant: TimestralVariant::M5,
            database_config: PathBuf::from("forecast-db-config.toml"),
            connection: None,
            target: "verbrauch".to_string(),
            covariates: Vec::new(),
            history_days: 16,
            horizon_steps: 0,
            quantile: 0.5,
            timezone: "local".to_string(),
            zone: Zone::Local,
        };
        assert!(matches!(
            load.pipeline_config(utc(0)),
            Err(PipelineError::InvalidHorizon { hours: 0 })
        ));
    }

    #[test]
    fn the_output_validation_rejects_a_mismatched_model_horizon() {
        // The shape and the input horizon must match the request.
        // The numbers are hourly step counts (one step = one hour).
        assert!(validate_output((1, 1, 72, 3), 72, 72).is_ok());
        assert!(matches!(
            validate_output((1, 1, 72, 3), 71, 72),
            Err(PipelineError::HorizonMismatch {
                model: 71,
                expected: 72
            })
        ));
        // A wrong shape fails before the horizon check.
        assert!(matches!(
            validate_output((2, 1, 72, 3), 72, 72),
            Err(PipelineError::UnexpectedShape(_, 72))
        ));
        assert!(matches!(
            validate_output((1, 1, 72, 0), 72, 72),
            Err(PipelineError::UnexpectedShape(_, 72))
        ));
    }

    #[test]
    fn the_zone_comes_from_the_config_timezone() {
        // The zone has one source of truth: LoadForecast::zone()
        // returns the zone parsed from forecast.timezone; callers
        // must not parse the zone string a second time.
        let berlin = forecast(ForecastConfig {
            timezone: "Europe/Berlin".into(),
            ..Default::default()
        });
        assert_eq!(berlin.zone(), Zone::Named(Tz::Europe__Berlin));
        let local = forecast(ForecastConfig::default());
        assert_eq!(local.zone(), Zone::Local);
    }

    #[test]
    fn the_variant_parser_knows_every_variant() {
        // The parser is the single source of truth for the variant
        // list: the config validation and the forecast resolution
        // both use it.
        for name in ["m5", "m28", "m123", "m209"] {
            assert!(
                parse_variant(name).is_some(),
                "{name} must be a known variant"
            );
        }
        assert!(parse_variant("m7").is_none());
    }

    #[test]
    fn zones_parse_and_agree_on_utc_instants() {
        assert_eq!(Zone::parse("local").expect("local must parse"), Zone::Local);
        let named = Zone::parse("Europe/Berlin").expect("IANA name must parse");
        assert_eq!(named, Zone::Named(Tz::Europe__Berlin));
        assert!(Zone::parse("Mars/Olympus").is_err());

        // The same UTC instant maps to the same instant in every zone.
        let instant = DateTime::<Utc>::from_timestamp(0, 0).expect("a valid UTC time");
        assert_eq!(
            Zone::Named(Tz::Europe__Berlin)
                .as_fixed_offset(instant)
                .timestamp(),
            instant.timestamp()
        );
        assert_eq!(
            Zone::Local.as_fixed_offset(instant).timestamp(),
            instant.timestamp()
        );
    }

    #[test]
    fn the_quantile_select_picks_the_nearest_level() {
        let levels = [0.1, 0.25, 0.5, 0.75, 0.9];
        assert_eq!(select_quantile_level(&levels, 0.5).expect("must select"), 2);
        assert_eq!(select_quantile_level(&levels, 0.3).expect("must select"), 1);
        assert_eq!(
            select_quantile_level(&levels, 0.65).expect("must select"),
            3
        );
        // Below and above the range: the edge level.
        assert_eq!(select_quantile_level(&levels, 0.0).expect("must select"), 0);
        assert_eq!(select_quantile_level(&levels, 1.0).expect("must select"), 4);
    }

    #[test]
    fn the_quantile_select_is_deterministic_on_ties() {
        // 0.4 is equidistant from 0.3 and 0.5: the lower level wins.
        let levels = [0.3, 0.5];
        assert_eq!(select_quantile_level(&levels, 0.4).expect("must select"), 0);
        // A single level always wins.
        assert_eq!(select_quantile_level(&[0.9], 0.1).expect("must select"), 0);
    }

    #[test]
    fn no_quantile_levels_are_an_error() {
        assert!(matches!(
            select_quantile_level(&[], 0.5),
            Err(PipelineError::NoQuantiles)
        ));
    }

    #[test]
    fn the_hourly_values_pass_to_the_payload_unchanged() {
        // One model value is one hourly payload value: the count and
        // the order stay the same (the run reads one value per
        // step; the shape check guarantees the step count).
        let values = [100.0_f32, 200.5, 300.0, 0.0];
        assert_eq!(
            check_values(&values).expect("must work"),
            vec![100.0, 200.5, 300.0, 0.0]
        );
    }

    #[test]
    fn non_finite_and_negative_values_are_rejected() {
        // Reject negative and non-finite values; do not clamp them.
        assert!(matches!(
            check_values(&[f32::NAN, 1.0]),
            Err(PipelineError::NonFiniteValue)
        ));
        assert!(matches!(
            check_values(&[1.0, f32::INFINITY]),
            Err(PipelineError::NonFiniteValue)
        ));
        assert!(matches!(
            check_values(&[1.0, -1.0]),
            Err(PipelineError::NegativeValue(-1.0))
        ));
        // Zero is a valid load value.
        assert_eq!(check_values(&[0.0]).expect("must work"), vec![0.0]);
    }

    #[test]
    fn the_payload_has_the_eos_field_names_and_format() {
        let start = utc(1733824800); // 2024-12-10 10:00:00 UTC.
        let payload = build_payload(start, vec![100.5, 200.0]);
        let json = serde_json::to_value(&payload).expect("must serialize");
        assert_eq!(
            json["start_datetime"], "2024-12-10T10:00:00Z",
            "the start must be RFC 3339; UTC uses the Z designator"
        );
        assert_eq!(json["interval"], "1 hour");
        assert_eq!(
            json["loadforecast_power_w"]
                .as_array()
                .expect("array")
                .len(),
            2
        );
        assert_eq!(json["loadforecast_power_w"][0], 100.5);
        assert_eq!(json["loadforecast_power_w"][1], 200.0);
    }

    #[test]
    fn the_payload_start_keeps_an_explicit_non_utc_offset() {
        // A +01:00 start must carry the offset, so EOS keeps the
        // instant even when the container zone differs.
        let start = DateTime::parse_from_rfc3339("2026-12-13T12:00:00+01:00")
            .expect("a valid instant")
            .fixed_offset();
        let payload = build_payload(start, vec![1.0]);
        let json = serde_json::to_value(&payload).expect("must serialize");
        assert_eq!(json["start_datetime"], "2026-12-13T12:00:00+01:00");
    }

    #[test]
    fn the_pipeline_config_uses_the_hourly_grid() {
        let load = forecast(ForecastConfig {
            history_days: 16,
            horizon_hours: 72,
            target: "verbrauch".into(),
            covariates: vec!["temperature".into(), "time:weekday".into()],
            connection: Some("influx".into()),
            ..Default::default()
        });
        // 2024-12-10 11:00 UTC.
        let start = utc(1733828400);
        let config = load.pipeline_config(start).expect("must build");

        // One step is one hour: the horizon step count equals the
        // configured horizon hours.
        assert_eq!(
            config.horizon,
            HorizonSpec::Steps(NonZeroUsize::new(72).expect("must be nonzero"))
        );
        assert_eq!(config.variant, Some(TimestralVariant::M5));
        assert_eq!(config.aggregation, Aggregation::TimeWeightedMean);
        // The model computes over abstract steps; the hourly step is
        // the native unit of the EOS import contract.
        assert_eq!(config.source.step.as_deref(), Some("1h"));
        assert_eq!(config.source.to.as_deref(), Some("2024-12-10T11:00:00Z"));
        // 16 days of history before the start.
        assert_eq!(config.source.from.as_deref(), Some("2024-11-24T11:00:00Z"));
        assert_eq!(config.source.connection.as_deref(), Some("influx"));
        assert_eq!(
            config.source.config_path,
            Some(std::path::PathBuf::from("forecast-db-config.toml"))
        );
        assert_eq!(config.values.len(), 1);
        assert_eq!(config.covariates.len(), 2);
        assert!(config.known_covariates.is_empty());
        // Time features configure the time zone.
        assert_eq!(config.source.timezone.as_deref(), Some("local"));
        // The payload holds one value per hour: 72 hours, 72 values.
        assert_eq!(load.hourly_values(), 72);
    }

    #[test]
    fn the_pipeline_config_without_time_features_has_no_timezone() {
        let load = forecast(ForecastConfig {
            covariates: vec!["temperature".into()],
            ..Default::default()
        });
        let config = load.pipeline_config(utc(0)).expect("must build");
        assert_eq!(config.source.timezone, None);
    }

    #[test]
    fn a_zero_horizon_is_a_clear_horizon_error() {
        // A zero horizon is not a timestamp problem: it gets its own
        // error, so the log names the real fault.
        let result = LoadForecast::from_config(&Config {
            eos: Default::default(),
            forecast: ForecastConfig {
                horizon_hours: 0,
                ..Default::default()
            },
        });
        match result {
            Err(PipelineError::InvalidHorizon { hours }) => assert_eq!(hours, 0),
            other => panic!("the horizon error is expected, got {other:?}"),
        }
    }

    #[test]
    fn an_unknown_variant_is_rejected() {
        let result = LoadForecast::from_config(&Config {
            eos: Default::default(),
            forecast: ForecastConfig {
                variant: "m7".into(),
                ..Default::default()
            },
        });
        assert!(matches!(result, Err(PipelineError::UnknownVariant(_))));
    }
}
