//! Shared types that cross module boundaries (design.md section 3.1).
//!
//! [`ControlLimits`] is the physics language of the system: the guard
//! computes it, `DeviceControl` applies it. Both concepts meet here so
//! that guard and control share one definition.

use std::collections::BTreeMap;

use chrono::{DateTime, FixedOffset};
use device_lib::types::SensorValue;

/// Permission boundaries in watts — the physics language of the system.
///
/// The agent never commands power flows; it only sets what the inverter
/// is allowed to do within its own autonomous mode (ADR 0001).
#[derive(Debug, Clone, PartialEq)]
pub struct ControlLimits {
    /// Charge ceiling in watts.
    pub charge_limit_w: f64,
    /// Discharge ceiling in watts.
    pub discharge_limit_w: f64,
    /// Grid-charge ceiling in watts; `None` (and `Some(0.0)`) means
    /// "no grid charging". Phase 1: always `None`, never written to a
    /// register (grid charging needs further inverter-side
    /// configuration; see design.md section 10). The field exists for
    /// interface stability: EOS plans grid charge as a fine-grained
    /// factor, so a bool would discard the plan's granularity — a watt
    /// ceiling is the lossless intermediate language from which the
    /// amps for the grid-charge-current register can later be derived.
    pub grid_charge_limit_w: Option<f64>,
}

impl ControlLimits {
    /// Limits that allow nothing: battery idle, inverter autonomous for
    /// the household. Used when the SoC is stale or invalid.
    pub fn idle() -> Self {
        Self {
            charge_limit_w: 0.0,
            discharge_limit_w: 0.0,
            grid_charge_limit_w: None,
        }
    }
}

/// One battery SoC reading: the charge state in percent (0..=100) and
/// the time the reading was taken (UTC-normalised).
///
/// A [`MeterSnapshot`] carries this sample; the guard reads only it
/// from the snapshot. Values outside 0..=100 (including NaN) are
/// invalid: the snapshot still carries them, and the guard treats an
/// invalid SoC as stale (design.md section 3.2).
#[derive(Debug, Clone, PartialEq)]
pub struct SoCSample {
    /// State of charge in percent. Values outside 0..=100 (including
    /// NaN from a garbage register reading) are invalid.
    pub soc_pct: f64,
    /// Time the reading was taken.
    pub taken_at: DateTime<FixedOffset>,
}

/// Cumulative energy counters in kWh, as read from the inverter
/// (design.md section 3.4, ADR 0003). The agent pushes them to EOS
/// unchanged; it integrates no power.
#[derive(Debug, Clone, PartialEq)]
pub struct MeterCounters {
    /// Cumulative grid import energy, in kWh.
    pub grid_import_kwh: f64,
    /// Cumulative grid export energy, in kWh.
    pub grid_export_kwh: f64,
    /// Cumulative household load energy, in kWh.
    pub load_kwh: f64,
    /// Cumulative PV production energy, in kWh.
    pub pv_production_kwh: f64,
}

/// The complete raw sensor set of one device reading: sensor name
/// (from the device definition) mapped to its parsed value.
///
/// The set is mandatory in a snapshot (design.md section 3.4) because
/// MQTT publishes every raw sensor as a Home Assistant entity. Values
/// stay as parsed `SensorValue`s, preserving numbers, booleans, and
/// mapped text for MQTT and logging.
pub type RawSensors = BTreeMap<String, SensorValue>;

/// One reading cycle (design.md section 3.4): meter counters, battery
/// SoC, signed instantaneous watts, timestamp, and the complete raw
/// sensor set.
///
/// The instantaneous watts are for telemetry; the guard uses only the
/// SoC sample. Each instantaneous
/// channel is `Option`: a meter config may name no sensor for a
/// channel, or the device definition may lack it — then the snapshot
/// carries `None` instead of a made-up zero.
#[derive(Debug, Clone, PartialEq)]
pub struct MeterSnapshot {
    /// Cumulative kWh counters from the inverter.
    pub counters: MeterCounters,
    /// Battery SoC sample. The snapshot carries invalid SoC values;
    /// the guard treats them as stale.
    pub soc: SoCSample,
    /// Signed PV production power, in watts.
    pub pv_w: Option<f64>,
    /// Signed household load power, in watts.
    pub load_w: Option<f64>,
    /// Signed grid power, in watts.
    pub grid_w: Option<f64>,
    /// Signed battery power, in watts.
    pub battery_w: Option<f64>,
    /// Time the reading was taken (UTC-normalised). The EOS measurement
    /// push uses this timestamp, not the push time (design.md section
    /// 3.5).
    pub taken_at: DateTime<FixedOffset>,
    /// The complete raw sensor set of the reading.
    pub sensors: RawSensors,
}

#[cfg(test)]
mod tests {
    use super::*;
    use chrono::TimeZone;

    #[test]
    fn idle_limits_allow_nothing_and_no_grid_charge() {
        let limits = ControlLimits::idle();
        assert_eq!(limits.charge_limit_w, 0.0);
        assert_eq!(limits.discharge_limit_w, 0.0);
        assert_eq!(limits.grid_charge_limit_w, None);
    }

    #[test]
    fn soc_sample_holds_percent_and_time() {
        let taken_at = FixedOffset::east_opt(0)
            .expect("UTC offset must exist")
            .with_ymd_and_hms(2026, 12, 12, 10, 0, 0)
            .unwrap();
        let sample = SoCSample {
            soc_pct: 42.5,
            taken_at,
        };
        assert_eq!(sample.soc_pct, 42.5);
        assert_eq!(sample.taken_at, taken_at);
    }

    #[test]
    fn meter_snapshot_carries_counters_soc_watts_and_raw_sensors() {
        let taken_at = FixedOffset::east_opt(0)
            .expect("UTC offset must exist")
            .with_ymd_and_hms(2026, 12, 12, 10, 0, 0)
            .unwrap();
        let mut sensors = RawSensors::new();
        sensors.insert("Battery 1 SOC".to_string(), SensorValue::Unsigned(42));
        let snapshot = MeterSnapshot {
            counters: MeterCounters {
                grid_import_kwh: 1000.0,
                grid_export_kwh: 2000.0,
                load_kwh: 3000.0,
                pv_production_kwh: 4000.0,
            },
            soc: SoCSample {
                soc_pct: 42.0,
                taken_at,
            },
            pv_w: Some(1000.0),
            load_w: Some(800.0),
            grid_w: None,
            battery_w: None,
            taken_at,
            sensors,
        };
        assert_eq!(snapshot.counters.grid_import_kwh, 1000.0);
        assert_eq!(snapshot.counters.pv_production_kwh, 4000.0);
        assert_eq!(snapshot.soc.soc_pct, 42.0);
        assert_eq!(snapshot.pv_w, Some(1000.0));
        // An absent instantaneous channel stays None; it is no zero.
        assert_eq!(snapshot.grid_w, None);
        assert_eq!(snapshot.battery_w, None);
        assert_eq!(snapshot.taken_at, taken_at);
        assert_eq!(snapshot.sensors.len(), 1);
    }
}
