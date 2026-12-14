//! The EOS plan adapter (design.md section 3.3).
//!
//! [`EosPlanSource`] fetches the OHMRAKEL42 solution from the EOS REST
//! endpoint and maps it into the normalized plan types. It polls only
//! (ADR 0008): no callback, no run trigger. A fetch error is an `Err`;
//! the runtime loop (a later part) then keeps the previous plan state.

use std::time::Duration;

use anyhow::Context;
use chrono::{DateTime, FixedOffset, TimeDelta, Utc};
use serde::Deserialize;
use thiserror::Error;

use crate::eos::EosHttpClient;
use crate::plan::{
    derive_slot_grid, DeviceSlot, Plan, PlanError, PlanSource, PlanWarning, StorageDevicePlan,
};

/// The path of the OHMRAKEL42 solution on the EOS REST endpoint.
const SOLUTION_PATH: &str = "/v1/energy-management/optimization/solution/OHMRAKEL42";

/// A plan fetch must not hang the loop: the request times out after a
/// few seconds (design.md section 3.3: "must not block longer than a
/// few seconds").
const DEFAULT_TIMEOUT: Duration = Duration::from_secs(5);

/// Why an EOS plan is rejected before it becomes a [`Plan`].
#[derive(Debug, Error)]
pub enum EosPlanError {
    #[error("EOS plan body is not valid JSON: {0}")]
    InvalidJson(#[source] serde_json::Error),

    #[error("interval_seconds must be 900 or 3600, got {0}")]
    InvalidIntervalSeconds(i64),

    #[error("the solution is from algorithm '{found}', but the endpoint promises OHMRAKEL42")]
    UnexpectedAlgorithm { found: String },

    #[error("the plan lists no battery devices")]
    NoBatteries,

    #[error("storage limits for device '{0}' are missing in the plan")]
    MissingStorageLimits(String),

    #[error("storage limit '{key}' must not be negative, got {value}")]
    NegativeStorageLimit { key: String, value: f64 },

    #[error("control '{key}' is missing for device '{device_id}'")]
    MissingControl { device_id: String, key: String },

    #[error("control '{key}' holds {found} values; the plan needs {expected} slots")]
    ControlLengthMismatch {
        key: String,
        found: usize,
        expected: usize,
    },

    #[error("slot factor {value} of '{key}' at index {index} must be within 0.0..=1.0")]
    FactorOutOfRange {
        key: String,
        index: usize,
        value: f64,
    },

    #[error("pv_charge value {value} of '{key}' at index {index} must be 0 or 1")]
    PvChargeNotBinary {
        key: String,
        index: usize,
        value: f64,
    },

    #[error(transparent)]
    SlotGrid(#[from] PlanError),
}

/// The warning of an EOS solution. The device list EOS sends with a
/// warning is not needed for the mapping and is ignored.
#[derive(Debug, Deserialize)]
struct EosWarning {
    code: String,
    message: String,
}

/// The storage limits of one device, as EOS sends them. Unknown
/// fields (efficiency, grid-charge power) are ignored.
#[derive(Debug, Deserialize)]
struct EosStorageLimits {
    capacity_wh: f64,
    initial_soc_percentage: f64,
    min_soc_percentage: f64,
    max_charge_power_w: f64,
    max_discharge_power_w: f64,
}

/// The fields the agent needs from one OHMRAKEL42 solution. EOS adds
/// more fields (objective, statistics, ...); they are ignored.
#[derive(Debug, Deserialize)]
struct Ohmrakel42Solution {
    algorithm: String,
    id: String,
    generated_at: DateTime<FixedOffset>,
    start_datetime: DateTime<FixedOffset>,
    interval_seconds: i64,
    first_slot_fraction: f64,
    battery_ids: Vec<String>,
    storage_limits: std::collections::HashMap<String, EosStorageLimits>,
    controls: std::collections::HashMap<String, Vec<f64>>,
    #[serde(default)]
    warnings: Vec<EosWarning>,
}

/// Parse an EOS plan body into the normalized plan types.
pub fn parse_plan(body: &str) -> Result<Plan, EosPlanError> {
    let solution: Ohmrakel42Solution =
        serde_json::from_str(body).map_err(EosPlanError::InvalidJson)?;
    plan_from_solution(&solution)
}

/// Map a parsed OHMRAKEL42 solution into the normalized plan types
/// (design.md section 3.3). Every slot factor must be finite and
/// within 0.0..=1.0; a bad factor rejects the whole plan (a NaN
/// grid_charge would otherwise pass silently). `pv_charge` values
/// outside {0, 1} are rejected too — the agent does not clamp: a
/// value it does not understand means it does not understand the
/// plan.
fn plan_from_solution(solution: &Ohmrakel42Solution) -> Result<Plan, EosPlanError> {
    // The endpoint promises an OHMRAKEL42 solution; check it anyway.
    if solution.algorithm != "OHMRAKEL42" {
        return Err(EosPlanError::UnexpectedAlgorithm {
            found: solution.algorithm.clone(),
        });
    }
    if solution.battery_ids.is_empty() {
        return Err(EosPlanError::NoBatteries);
    }
    let interval = match solution.interval_seconds {
        900 | 3600 => TimeDelta::seconds(solution.interval_seconds),
        other => return Err(EosPlanError::InvalidIntervalSeconds(other)),
    };

    // Slot count comes from the controls; every control of a device
    // must hold the same number of values.
    let n_slots = solution
        .controls
        .get(&format!("{}_discharge_limit", solution.battery_ids[0]))
        .map(Vec::len)
        .ok_or_else(|| EosPlanError::MissingControl {
            device_id: solution.battery_ids[0].clone(),
            key: format!("{}_discharge_limit", solution.battery_ids[0]),
        })?;

    let grid = derive_slot_grid(
        utc(solution.start_datetime),
        interval,
        n_slots,
        solution.first_slot_fraction,
    )?;

    let mut devices = Vec::with_capacity(solution.battery_ids.len());
    for device_id in &solution.battery_ids {
        let limits = solution
            .storage_limits
            .get(device_id)
            .ok_or_else(|| EosPlanError::MissingStorageLimits(device_id.clone()))?;

        // A negative power limit makes no sense: the agent does not
        // clamp — the plan is rejected and the previous plan stays.
        // A NaN also fails this check (NaN is neither `>= 0.0` nor
        // `< 0.0`, so the `is_nan` arm catches it).
        for (key, value) in [
            ("max_charge_power_w", limits.max_charge_power_w),
            ("max_discharge_power_w", limits.max_discharge_power_w),
        ] {
            if value.is_nan() || value < 0.0 {
                return Err(EosPlanError::NegativeStorageLimit {
                    key: key.to_string(),
                    value,
                });
            }
        }

        let grid_charge = factor_array(solution, device_id, "grid_charge", n_slots)?;
        let discharge = factor_array(solution, device_id, "discharge_limit", n_slots)?;
        let export = factor_array(solution, device_id, "export", n_slots)?;
        let pv_charge = pv_charge_array(solution, device_id, n_slots)?;

        let slots = grid
            .starts
            .iter()
            .zip(&grid_charge)
            .zip(&discharge)
            .zip(&export)
            .zip(&pv_charge)
            .map(
                |((((start, grid_charge), discharge), export), pv_charge)| DeviceSlot {
                    start: utc(*start),
                    discharge_ceiling: *discharge,
                    grid_charge: *grid_charge,
                    pv_charge: *pv_charge,
                    export: *export,
                },
            )
            .collect();

        devices.push(StorageDevicePlan {
            device_id: device_id.clone(),
            capacity_wh: limits.capacity_wh,
            initial_soc_pct: limits.initial_soc_percentage,
            min_soc_pct: limits.min_soc_percentage,
            max_charge_w: limits.max_charge_power_w,
            max_discharge_w: limits.max_discharge_power_w,
            slots,
        });
    }

    let warnings = solution
        .warnings
        .iter()
        .map(|warning| match warning.code.as_str() {
            "battery_soc_missing" => PlanWarning::BatterySocMissing,
            // Keep the human text: operators need it for unknown codes.
            _ => PlanWarning::Unknown(format!("{}: {}", warning.code, warning.message)),
        })
        .collect();

    Ok(Plan {
        // The EOS solution id already has the "ohmrakel42@<time>"
        // shape, and it names this exact plan.
        source: solution.id.clone(),
        generated_at: utc(solution.generated_at),
        start: utc(solution.start_datetime),
        interval,
        first_slot_fraction: solution.first_slot_fraction,
        valid_until: grid.valid_until,
        warnings,
        devices,
    })
}

/// One of the four factor controls of a device: present, of the
/// right length, and every value finite and within 0.0..=1.0.
fn factor_array(
    solution: &Ohmrakel42Solution,
    device_id: &str,
    control: &str,
    n_slots: usize,
) -> Result<Vec<f64>, EosPlanError> {
    let key = format!("{device_id}_{control}");
    let values = solution
        .controls
        .get(&key)
        .ok_or_else(|| EosPlanError::MissingControl {
            device_id: device_id.to_string(),
            key: key.clone(),
        })?;
    if values.len() != n_slots {
        return Err(EosPlanError::ControlLengthMismatch {
            key,
            found: values.len(),
            expected: n_slots,
        });
    }
    for (index, value) in values.iter().enumerate() {
        // NaN is not in any range, so NaN is rejected here too.
        if !(0.0..=1.0).contains(value) {
            return Err(EosPlanError::FactorOutOfRange {
                key,
                index,
                value: *value,
            });
        }
    }
    Ok(values.clone())
}

/// The `pv_charge` control of a device: every value must be 0 or 1.
fn pv_charge_array(
    solution: &Ohmrakel42Solution,
    device_id: &str,
    n_slots: usize,
) -> Result<Vec<bool>, EosPlanError> {
    let key = format!("{device_id}_pv_charge");
    let values = solution
        .controls
        .get(&key)
        .ok_or_else(|| EosPlanError::MissingControl {
            device_id: device_id.to_string(),
            key: key.clone(),
        })?;
    if values.len() != n_slots {
        return Err(EosPlanError::ControlLengthMismatch {
            key,
            found: values.len(),
            expected: n_slots,
        });
    }
    let mut flags = Vec::with_capacity(values.len());
    for (index, value) in values.iter().enumerate() {
        match value {
            0.0 => flags.push(false),
            1.0 => flags.push(true),
            other => {
                return Err(EosPlanError::PvChargeNotBinary {
                    key,
                    index,
                    value: *other,
                })
            }
        }
    }
    Ok(flags)
}

/// Normalized a plan time to UTC (design.md section 3.2: all time
/// comparisons happen in UTC).
fn utc(time: DateTime<FixedOffset>) -> DateTime<FixedOffset> {
    time.with_timezone(&Utc).fixed_offset()
}

/// Fetches the OHMRAKEL42 plan from EOS and maps it into the
/// normalized plan types. Polling only (ADR 0008); the runtime loop
/// decides the cadence (design.md section 4).
pub struct EosPlanSource {
    http: EosHttpClient,
}

impl EosPlanSource {
    /// A source for the EOS at `base_url`, with the default timeout.
    pub fn new(base_url: &str) -> Self {
        Self {
            http: EosHttpClient::new(base_url, DEFAULT_TIMEOUT),
        }
    }

    /// A source with an explicit request timeout (tests use a short
    /// one).
    #[cfg(test)]
    fn with_timeout(base_url: &str, timeout: Duration) -> Self {
        Self {
            http: EosHttpClient::new(base_url, timeout),
        }
    }

    /// The full solution URL.
    fn solution_url(&self) -> String {
        self.http.url(SOLUTION_PATH)
    }
}

#[async_trait::async_trait]
impl PlanSource for EosPlanSource {
    /// Fetch the plan. 404 (no plan yet) gives `Ok(None)`; every
    /// other problem gives an `Err` — the caller keeps the previous
    /// plan state (design.md section 4).
    async fn current_plan(&mut self) -> anyhow::Result<Option<Plan>> {
        let url = self.solution_url();
        let client = self.http.client()?;
        let response = client
            .get(&url)
            .send()
            .await
            .with_context(|| format!("cannot fetch the EOS plan from {url}"))?;
        if response.status() == reqwest::StatusCode::NOT_FOUND {
            return Ok(None);
        }
        let status = response.status();
        if !status.is_success() {
            anyhow::bail!("EOS plan fetch failed: {url} answered {status}");
        }
        let body = response
            .text()
            .await
            .with_context(|| format!("cannot read the EOS plan body from {url}"))?;
        Ok(Some(
            parse_plan(&body).context("the EOS plan body is not a valid plan")?,
        ))
    }
}

#[cfg(test)]
mod tests {
    use crate::plan::eos::*;
    use crate::plan::PlanSource;
    use crate::plan::PlanWarning;
    use chrono::{DateTime, FixedOffset, TimeDelta, TimeZone};

    const FIXTURE: &str = include_str!("../../tests/fixtures/ohmrakel42_plan.json");

    fn utc() -> FixedOffset {
        FixedOffset::east_opt(0).expect("UTC offset must exist")
    }

    fn at(hour: u32, minute: u32) -> DateTime<FixedOffset> {
        utc()
            .with_ymd_and_hms(2026, 12, 12, hour, minute, 0)
            .unwrap()
    }

    fn fixture_solution() -> Ohmrakel42Solution {
        serde_json::from_str(FIXTURE).expect("fixture must be valid EOS JSON")
    }

    fn parse_solution(solution: &Ohmrakel42Solution) -> Result<Plan, EosPlanError> {
        plan_from_solution(solution)
    }

    #[test]
    fn fixture_plan_maps_to_the_normalized_types() {
        let plan = parse_solution(&fixture_solution()).expect("fixture plan must parse");

        // Identity and time grid.
        assert_eq!(plan.source, "ohmrakel42@2026-12-12T13:04:43.020641Z");
        assert_eq!(
            plan.generated_at,
            DateTime::parse_from_rfc3339("2026-12-12T13:04:43.020801Z")
                .unwrap()
                .with_timezone(&utc())
                .fixed_offset()
        );
        assert_eq!(plan.start, at(13, 0)); // 14:00 +01:00, normalised to UTC
        assert_eq!(plan.interval, TimeDelta::seconds(3600));
        assert!((plan.first_slot_fraction - 0.9227952788888889).abs() < 1e-12);
        // 4 slots of one hour from 13:00 UTC.
        assert_eq!(plan.valid_until, at(17, 0));

        // The live plan carries the battery_soc_missing warning.
        assert_eq!(plan.warnings, vec![PlanWarning::BatterySocMissing]);

        // Exactly one device with its storage limits.
        assert_eq!(plan.devices.len(), 1);
        let device = &plan.devices[0];
        assert_eq!(device.device_id, "battery1");
        assert_eq!(device.capacity_wh, 11040.0);
        assert_eq!(device.initial_soc_pct, 0.0);
        assert_eq!(device.min_soc_pct, 15.0);
        assert_eq!(device.max_charge_w, 11673.6);
        assert_eq!(device.max_discharge_w, 11673.6);

        // All 4 (trimmed) slots map, in order.
        assert_eq!(
            device.slots.iter().map(|s| s.start).collect::<Vec<_>>(),
            vec![at(13, 0), at(14, 0), at(15, 0), at(16, 0)]
        );
        let discharge: Vec<f64> = device.slots.iter().map(|s| s.discharge_ceiling).collect();
        assert_eq!(discharge, vec![0.0, 1.0, 0.0, 0.0]);
        for slot in &device.slots {
            assert_eq!(slot.grid_charge, 0.0);
            assert!(slot.pv_charge);
            assert_eq!(slot.export, 0.0);
        }
    }

    #[test]
    fn malformed_json_is_rejected() {
        assert!(matches!(
            parse_plan("this is not JSON"),
            Err(EosPlanError::InvalidJson(_))
        ));
    }

    #[test]
    fn invalid_interval_seconds_is_rejected() {
        let mut solution = fixture_solution();
        solution.interval_seconds = 1800;
        assert!(matches!(
            parse_solution(&solution),
            Err(EosPlanError::InvalidIntervalSeconds(1800))
        ));

        // 900 is the other valid EOS interval.
        let mut solution = fixture_solution();
        solution.interval_seconds = 900;
        let plan = parse_solution(&solution).expect("900 s must be valid");
        assert_eq!(plan.interval, TimeDelta::seconds(900));
    }

    #[test]
    fn negative_storage_limits_reject_the_plan() {
        // A negative charge power makes no sense: the plan is
        // rejected and the previous plan stays (the loop keeps it on
        // any parse error).
        let mut solution = fixture_solution();
        solution
            .storage_limits
            .get_mut("battery1")
            .expect("the fixture carries the battery1 limits")
            .max_charge_power_w = -1.0;
        assert!(matches!(
            parse_solution(&solution),
            Err(EosPlanError::NegativeStorageLimit { .. })
        ));

        let mut solution = fixture_solution();
        solution
            .storage_limits
            .get_mut("battery1")
            .expect("the fixture carries the battery1 limits")
            .max_discharge_power_w = -0.5;
        assert!(matches!(
            parse_solution(&solution),
            Err(EosPlanError::NegativeStorageLimit { .. })
        ));

        // A NaN also fails the check.
        let mut solution = fixture_solution();
        solution
            .storage_limits
            .get_mut("battery1")
            .expect("the fixture carries the battery1 limits")
            .max_charge_power_w = f64::NAN;
        assert!(matches!(
            parse_solution(&solution),
            Err(EosPlanError::NegativeStorageLimit { .. })
        ));

        // Zero stays valid: 0 W means no power.
        let mut solution = fixture_solution();
        solution
            .storage_limits
            .get_mut("battery1")
            .expect("the fixture carries the battery1 limits")
            .max_charge_power_w = 0.0;
        assert!(parse_solution(&solution).is_ok());
    }

    #[test]
    fn nan_or_out_of_range_factors_reject_the_plan() {
        for bad in [f64::NAN, -0.1, 1.5] {
            let mut solution = fixture_solution();
            solution
                .controls
                .insert("battery1_discharge_limit".to_string(), vec![bad; 4]);
            assert!(
                matches!(
                    parse_solution(&solution),
                    Err(EosPlanError::FactorOutOfRange { .. })
                ),
                "factor {bad} must be rejected"
            );
        }
        // A NaN first_slot_fraction is rejected too.
        let mut solution = fixture_solution();
        solution.first_slot_fraction = f64::NAN;
        assert!(matches!(
            parse_solution(&solution),
            Err(EosPlanError::SlotGrid(
                crate::plan::PlanError::InvalidFirstSlotFraction(_)
            ))
        ));
    }

    #[test]
    fn a_solution_from_another_algorithm_is_rejected() {
        let mut solution = fixture_solution();
        solution.algorithm = "OTHER42".to_string();
        assert!(matches!(
            parse_solution(&solution),
            Err(EosPlanError::UnexpectedAlgorithm { .. })
        ));
    }

    #[test]
    fn zero_first_slot_fraction_is_accepted() {
        // The EOS range includes 0.0: slot 0 may be fully past.
        let mut solution = fixture_solution();
        solution.first_slot_fraction = 0.0;
        let plan = parse_solution(&solution).expect("0.0 must be accepted");
        assert_eq!(plan.first_slot_fraction, 0.0);
    }

    #[test]
    fn pv_charge_outside_zero_and_one_is_rejected() {
        // Decision: reject, do not clamp — a value outside {0, 1}
        // means the agent does not understand the plan.
        let mut solution = fixture_solution();
        solution
            .controls
            .insert("battery1_pv_charge".to_string(), vec![0.5; 4]);
        assert!(matches!(
            parse_solution(&solution),
            Err(EosPlanError::PvChargeNotBinary { .. })
        ));
    }

    #[test]
    fn unknown_warning_code_maps_to_unknown() {
        let mut solution = fixture_solution();
        solution.warnings.push(EosWarning {
            code: "some_future_code".to_string(),
            message: "the operator should read this".to_string(),
        });
        let plan = parse_solution(&solution).expect("plan must parse");
        assert!(plan.warnings.contains(&PlanWarning::Unknown(
            "some_future_code: the operator should read this".to_string()
        )));
    }

    #[test]
    fn control_length_mismatch_is_rejected() {
        let mut solution = fixture_solution();
        solution
            .controls
            .insert("battery1_grid_charge".to_string(), vec![0.0; 3]);
        assert!(matches!(
            parse_solution(&solution),
            Err(EosPlanError::ControlLengthMismatch { .. })
        ));
    }

    #[test]
    fn missing_control_or_storage_limits_is_rejected() {
        let mut solution = fixture_solution();
        solution.controls.remove("battery1_export");
        assert!(matches!(
            parse_solution(&solution),
            Err(EosPlanError::MissingControl { .. })
        ));

        let mut solution = fixture_solution();
        solution.storage_limits.remove("battery1");
        assert!(matches!(
            parse_solution(&solution),
            Err(EosPlanError::MissingStorageLimits(_))
        ));
    }

    /// A stub HTTP server on a free local port. It answers every
    /// request with the same canned response and keeps running.
    fn stub_server(status_line: &'static str, body: String) -> String {
        stub_server_with_delay(status_line, body, std::time::Duration::ZERO)
    }

    /// Like [`stub_server`], but waits `delay` before answering.
    fn stub_server_with_delay(
        status_line: &'static str,
        body: String,
        delay: std::time::Duration,
    ) -> String {
        use std::io::{Read, Write};
        use std::net::TcpListener;

        let listener = TcpListener::bind("127.0.0.1:0").expect("stub server must bind");
        let addr = listener
            .local_addr()
            .expect("stub server must report its address");
        std::thread::spawn(move || {
            for stream in listener.incoming() {
                let mut stream = match stream {
                    Ok(stream) => stream,
                    Err(_) => continue,
                };
                let body = body.clone();
                std::thread::spawn(move || {
                    let mut request = [0u8; 4096];
                    // Read the request headers; one read is enough
                    // for the small GET requests of these tests.
                    if stream.read(&mut request).is_err() {
                        return;
                    }
                    if !delay.is_zero() {
                        std::thread::sleep(delay);
                    }
                    let head = format!(
                        "{status_line}\r\ncontent-length: {}\r\nconnection: close\r\n\r\n",
                        body.len()
                    );
                    // A short-lived client may close before the server
                    // writes its response.
                    if let Err(error) = stream
                        .write_all(head.as_bytes())
                        .and_then(|()| stream.write_all(body.as_bytes()))
                        .and_then(|()| stream.flush())
                    {
                        eprintln!("stub server: client disconnected: {error}");
                    }
                });
            }
        });
        format!("http://{addr}")
    }

    #[tokio::test]
    async fn http_404_means_no_plan_yet() {
        let base_url = stub_server("HTTP/1.1 404 Not Found", String::new());
        let mut source = EosPlanSource::new(&base_url);
        assert!(source
            .current_plan()
            .await
            .expect("404 must be Ok(None)")
            .is_none());
    }

    #[tokio::test]
    async fn http_200_returns_the_plan() {
        let base_url = stub_server("HTTP/1.1 200 OK", FIXTURE.to_string());
        let mut source = EosPlanSource::new(&base_url);
        let plan = source
            .current_plan()
            .await
            .expect("200 with fixture body must give a plan")
            .expect("plan must be present");
        assert_eq!(plan.source, "ohmrakel42@2026-12-12T13:04:43.020641Z");
    }

    #[tokio::test]
    async fn http_error_status_is_an_error() {
        let base_url = stub_server("HTTP/1.1 500 Internal Server Error", String::new());
        let mut source = EosPlanSource::new(&base_url);
        assert!(source.current_plan().await.is_err());
    }

    #[tokio::test]
    async fn http_malformed_body_is_an_error() {
        let base_url = stub_server("HTTP/1.1 200 OK", "not a plan".to_string());
        let mut source = EosPlanSource::new(&base_url);
        assert!(source.current_plan().await.is_err());
    }

    #[tokio::test]
    async fn a_hung_server_cannot_block_the_source() {
        // The server waits 2 s; the source must give up after its
        // short timeout.
        let base_url = stub_server_with_delay(
            "HTTP/1.1 200 OK",
            FIXTURE.to_string(),
            std::time::Duration::from_secs(2),
        );
        let mut source =
            EosPlanSource::with_timeout(&base_url, std::time::Duration::from_millis(200));
        let start = std::time::Instant::now();
        assert!(source.current_plan().await.is_err());
        assert!(start.elapsed() < std::time::Duration::from_secs(2));
    }
}
