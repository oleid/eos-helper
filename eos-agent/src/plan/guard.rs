//! Guard: the active slot plus a fresh SoC sample into [`ControlLimits`]
//! (design.md section 3.2, ADR 0002).
//!
//! The guard is deterministic and does no IO: it reads no clock and no
//! device. All timestamps arrive as arguments, so every behaviour is
//! unit-testable without hardware.

use chrono::{DateTime, FixedOffset};

use crate::config::Config;
use crate::plan::ActiveSlot;
use crate::types::{ControlLimits, SoCSample};

/// The guard's view of the configuration: SoC floor/ceiling plus
/// hysteresis, the rated powers, and the grid import/export limits.
/// Policy is not configurable in Phase 1: `grid_charge_limit_w` is
/// always `None` and grid charge / export are warn-only (ADR 0007).
#[derive(Debug, Clone, PartialEq)]
pub struct GuardConfig {
    /// Lower SoC bound, in percent; discharge stops at this bound.
    pub soc_min_pct: f64,
    /// Upper SoC bound, in percent; charge stops at this bound.
    pub soc_max_pct: f64,
    /// Hysteresis band in percentage points: after the charge ceiling
    /// stopped at `soc_max_pct`, charging resumes only at
    /// `soc_max_pct - soc_hysteresis_pct`.
    pub soc_hysteresis_pct: f64,
    /// A SoC older than this many seconds is stale.
    pub soc_max_age_s: u64,
    /// Rated charge power of the battery system, in watts.
    pub rated_charge_power_w: f64,
    /// Rated discharge power of the battery system, in watts.
    pub rated_discharge_power_w: f64,
    /// Grid import limit, in watts; bounds the charge ceiling.
    pub grid_import_limit_w: f64,
    /// Grid export limit, in watts; bounds the discharge ceiling.
    pub grid_export_limit_w: f64,
}

impl GuardConfig {
    /// Builds the guard view from the full configuration.
    pub fn from_config(config: &Config) -> Self {
        Self {
            soc_min_pct: config.soc.min_pct,
            soc_max_pct: config.soc.max_pct,
            soc_hysteresis_pct: config.soc.hysteresis_pct,
            soc_max_age_s: config.soc.max_age_s,
            rated_charge_power_w: config.inverter.rated_charge_power_w,
            rated_discharge_power_w: config.inverter.rated_discharge_power_w,
            grid_import_limit_w: config.grid.import_limit_w,
            grid_export_limit_w: config.grid.export_limit_w,
        }
    }
}

/// A fact the caller can log. The guard raises warnings; it never logs
/// or writes anything itself.
#[derive(Debug, Clone, PartialEq)]
pub enum GuardWarning {
    /// The SoC is older than `soc_max_age_s`; both ceilings are zero.
    SoCStale { age_s: u64, max_age_s: u64 },

    /// The SoC is outside 0..=100 % or not a number; both ceilings
    /// are zero.
    SoCInvalid { soc_pct: f64 },

    /// The plan slot asks for grid charge. Phase 1: warn-only
    /// (ADR 0007); `grid_charge_limit_w` stays `None`.
    GridChargeRequested { factor: f64 },

    /// The plan slot asks for export. Phase 1: warn-only (ADR 0007).
    ExportRequested { factor: f64 },

    /// The charge ceiling was reduced by a configured clamp; the
    /// warning names the clamped ceiling in watts.
    ChargeClamped { limit_w: f64 },

    /// The discharge ceiling was reduced by a configured clamp; the
    /// warning names the clamped ceiling in watts.
    DischargeClamped { limit_w: f64 },
}

/// The result of one guard call: the limits for the caller plus the
/// warnings the caller can log.
#[derive(Debug, Clone, PartialEq)]
pub struct GuardOutput {
    /// The limits to hand to `DeviceControl::apply_limits`.
    pub limits: ControlLimits,
    /// Warnings of this call, in a fixed order.
    pub warnings: Vec<GuardWarning>,
}

/// Stateful wrapper around the guard computation.
///
/// State placement: the control loop holds one [`Guard`] across ticks.
/// It keeps the two pieces of memory the behaviour needs — the SoC
/// hysteresis latch and the last clamped values. The wrapper stays
/// deterministic and does no IO: the same calls always produce the
/// same result.
#[derive(Debug, Default)]
pub struct Guard {
    /// Hysteresis latch of the charge ceiling: `Some(true)` = charging
    /// stopped near `soc_max_pct`, `Some(false)` = charging allowed,
    /// `None` = no latch (the last call did not gate charging).
    charge_latch: Option<bool>,
    /// The last reported clamped ceilings: charge and discharge, with
    /// `None` where no clamp fired. Clamp warnings are emitted once
    /// per changed value, not per call.
    last_clamped: (Option<f64>, Option<f64>),
}

impl Guard {
    /// A fresh guard: no latch, no remembered clamp warnings.
    pub fn new() -> Self {
        Self::default()
    }

    /// Turns the active slot plus a fresh SoC sample into limits.
    ///
    /// Order of the work:
    /// 1. Policy warnings first (grid charge, export: warn-only,
    ///    ADR 0007).
    /// 2. SoC validity and freshness: an invalid or stale SoC zeroes
    ///    both ceilings; the hysteresis latch survives a stale gap so
    ///    charging does not restart on a guess.
    /// 3. Charge ceiling: open only when the plan allows charging,
    ///    then gated by the SoC-ceiling hysteresis latch; the cap is
    ///    the rated power and the plan's `max_charge_w`.
    /// 4. Discharge ceiling: slot factor x device limit, with the hard
    ///    SoC floor.
    /// 5. Clamps to the charge cap, the rated discharge power, and the
    ///    grid limits, with deduplicated clamp warnings.
    pub fn limits(
        &mut self,
        slot: &ActiveSlot<'_>,
        soc: &SoCSample,
        now: DateTime<FixedOffset>,
        config: &GuardConfig,
    ) -> GuardOutput {
        let mut warnings = Vec::new();

        // 1. Policy: warn-only in Phase 1.
        if slot.slot.grid_charge > 0.0 {
            warnings.push(GuardWarning::GridChargeRequested {
                factor: slot.slot.grid_charge,
            });
        }
        if slot.slot.export > 0.0 {
            warnings.push(GuardWarning::ExportRequested {
                factor: slot.slot.export,
            });
        }

        // 2. SoC validity and freshness.
        let age_s = (now - soc.taken_at).num_seconds();
        let soc_valid = soc.soc_pct.is_finite() && (0.0..=100.0).contains(&soc.soc_pct);
        if !soc_valid {
            warnings.push(GuardWarning::SoCInvalid {
                soc_pct: soc.soc_pct,
            });
            self.last_clamped = (None, None);
            return GuardOutput {
                limits: ControlLimits::idle(),
                warnings,
            };
        }
        let max_age = i64::try_from(config.soc_max_age_s).unwrap_or(i64::MAX);
        if age_s > max_age {
            warnings.push(GuardWarning::SoCStale {
                age_s: age_s as u64,
                max_age_s: config.soc_max_age_s,
            });
            self.last_clamped = (None, None);
            return GuardOutput {
                limits: ControlLimits::idle(),
                warnings,
            };
        }

        // 3. Charge ceiling with the SoC-ceiling hysteresis latch.
        // The cap is
        // the configured rated power and the plan's `max_charge_w`:
        // when EOS lowers the charge power (e.g. BMS derating) the
        // agent follows. A NaN plan value falls back to the rated
        // power (`min` ignores NaN); a negative one closes the
        // ceiling.
        let charge_cap_w = config
            .rated_charge_power_w
            .min(slot.device.max_charge_w)
            .max(0.0);
        let charge_allowed = slot.slot.pv_charge || slot.slot.grid_charge > 0.0;
        let charge_w = if !charge_allowed {
            // No charge in this slot: drop the latch.
            self.charge_latch = None;
            0.0
        } else {
            let mut stopped = self.charge_latch.unwrap_or(false);
            if soc.soc_pct >= config.soc_max_pct {
                stopped = true;
            } else if soc.soc_pct <= config.soc_max_pct - config.soc_hysteresis_pct {
                stopped = false;
            }
            self.charge_latch = Some(stopped);
            if stopped {
                0.0
            } else {
                charge_cap_w
            }
        };

        // 4. Discharge ceiling: factor x device limit, hard SoC floor.
        let factor = slot.slot.discharge_ceiling;
        let discharge_w = if factor.is_finite() && factor > 0.0 && soc.soc_pct > config.soc_min_pct
        {
            factor * slot.device.max_discharge_w
        } else {
            0.0
        };

        // 5. Clamps. The grid import limit bounds the charge ceiling
        // (charging from the grid alone can never pass it); the grid
        // export limit bounds the discharge ceiling (discharging into
        // the grid alone can never pass it). Both are conservative.
        let charge_limit_w = charge_w.min(charge_cap_w).min(config.grid_import_limit_w);
        let discharge_limit_w = discharge_w
            .min(config.rated_discharge_power_w)
            .min(config.grid_export_limit_w);
        let charge_clamped = charge_w > 0.0 && charge_limit_w < charge_w;
        let discharge_clamped = discharge_w > 0.0 && discharge_limit_w < discharge_w;

        // Clamp warnings fire once per changed value. Compare each
        // side separately, so a changed discharge value does not
        // repeat an unchanged charge warning.
        let clamped = (
            charge_clamped.then_some(charge_limit_w),
            discharge_clamped.then_some(discharge_limit_w),
        );
        if clamped.0 != self.last_clamped.0 {
            if let Some(limit_w) = clamped.0 {
                warnings.push(GuardWarning::ChargeClamped { limit_w });
            }
        }
        if clamped.1 != self.last_clamped.1 {
            if let Some(limit_w) = clamped.1 {
                warnings.push(GuardWarning::DischargeClamped { limit_w });
            }
        }
        self.last_clamped = clamped;

        GuardOutput {
            limits: ControlLimits {
                charge_limit_w,
                discharge_limit_w,
                // Phase 1 policy: never grid charging (ADR 0007).
                grid_charge_limit_w: None,
            },
            warnings,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::plan::{DeviceSlot, StorageDevicePlan};
    use chrono::TimeZone;

    fn utc() -> FixedOffset {
        FixedOffset::east_opt(0).expect("UTC offset must exist")
    }

    fn at(hour: u32, minute: u32, second: u32) -> DateTime<FixedOffset> {
        utc()
            .with_ymd_and_hms(2026, 12, 12, hour, minute, second)
            .unwrap()
    }

    fn config() -> GuardConfig {
        GuardConfig {
            soc_min_pct: 15.0,
            soc_max_pct: 95.0,
            soc_hysteresis_pct: 0.5,
            soc_max_age_s: 300,
            rated_charge_power_w: 11674.0,
            rated_discharge_power_w: 11674.0,
            // Above the rated powers, so these tests see unclamped
            // ceilings; the clamp tests lower the limits on purpose.
            grid_import_limit_w: 12000.0,
            grid_export_limit_w: 16000.0,
        }
    }

    /// One device with one slot, plus the resolved view of that slot.
    struct Fixture {
        device: StorageDevicePlan,
        slot: DeviceSlot,
    }

    impl Fixture {
        fn new(
            max_discharge_w: f64,
            discharge_ceiling: f64,
            grid_charge: f64,
            pv_charge: bool,
            export: f64,
        ) -> Self {
            let slot = DeviceSlot {
                start: at(10, 0, 0),
                discharge_ceiling,
                grid_charge,
                pv_charge,
                export,
            };
            let device = StorageDevicePlan {
                device_id: "battery1".to_string(),
                capacity_wh: 10000.0,
                initial_soc_pct: 50.0,
                min_soc_pct: 10.0,
                max_charge_w: 11674.0,
                max_discharge_w,
                slots: vec![slot.clone()],
            };
            Self { device, slot }
        }

        fn active(&self) -> ActiveSlot<'_> {
            ActiveSlot {
                device: &self.device,
                slot: &self.slot,
                remaining_fraction: 1.0,
            }
        }
    }

    fn sample(soc_pct: f64, taken_at: DateTime<FixedOffset>) -> SoCSample {
        SoCSample { soc_pct, taken_at }
    }

    /// One guard call at the fixed clock time 10:10:00.
    fn limits_of(
        guard: &mut Guard,
        active: &ActiveSlot<'_>,
        soc_pct: f64,
        taken_at: DateTime<FixedOffset>,
        config: &GuardConfig,
    ) -> GuardOutput {
        guard.limits(active, &sample(soc_pct, taken_at), at(10, 10, 0), config)
    }

    #[test]
    fn discharge_ceiling_is_the_slot_factor_times_the_device_limit() {
        let cfg = config();
        let cases: &[(f64, f64)] = &[
            (0.0, 0.0),
            (0.25, 2500.0),
            (0.5, 5000.0),
            (0.75, 7500.0),
            (1.0, 10000.0),
        ];
        for (factor, expected_w) in cases {
            let fx = Fixture::new(10000.0, *factor, 0.0, false, 0.0);
            let mut guard = Guard::new();
            let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
            assert_eq!(
                out.limits.discharge_limit_w, *expected_w,
                "factor {factor} must give {expected_w} W"
            );
            assert_eq!(out.limits.grid_charge_limit_w, None);
        }
    }

    #[test]
    fn negative_or_unknown_discharge_factors_are_treated_as_zero() {
        let cfg = config();
        for factor in [-0.5, f64::NAN] {
            let fx = Fixture::new(10000.0, factor, 0.0, false, 0.0);
            let mut guard = Guard::new();
            let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
            assert_eq!(out.limits.discharge_limit_w, 0.0);
        }
    }

    #[test]
    fn a_lower_plan_charge_cap_bounds_the_charge_ceiling() {
        let cfg = config();

        // The plan cap sits below the rated power: the cap follows
        // the plan value (EOS lowers the charge power, e.g. BMS
        // derating).
        let mut fx = Fixture::new(10000.0, 0.0, 0.0, true, 0.0);
        fx.device.max_charge_w = 5000.0;
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.charge_limit_w, 5000.0);

        // A zero plan cap closes the ceiling.
        let mut fx = Fixture::new(10000.0, 0.0, 0.0, true, 0.0);
        fx.device.max_charge_w = 0.0;
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.charge_limit_w, 0.0);
    }

    #[test]
    fn a_plan_charge_cap_above_the_rated_power_keeps_the_rated_power() {
        let cfg = config();
        let mut fx = Fixture::new(10000.0, 0.0, 0.0, true, 0.0);
        fx.device.max_charge_w = 20000.0;
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.charge_limit_w, 11674.0);
        // The rated power is the cap: no clamp warning fires.
        assert!(!out
            .warnings
            .iter()
            .any(|warning| matches!(warning, GuardWarning::ChargeClamped { .. })));
    }

    #[test]
    fn a_nan_plan_charge_cap_falls_back_to_the_rated_power() {
        let cfg = config();
        let mut fx = Fixture::new(10000.0, 0.0, 0.0, true, 0.0);
        // A broken plan value (NaN): f64::min ignores NaN, so the
        // cap falls back to the rated power.
        fx.device.max_charge_w = f64::NAN;
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(
            out.limits.charge_limit_w, 11674.0,
            "a NaN plan cap falls back to the rated power"
        );
    }

    #[test]
    fn charge_is_allowed_only_when_the_plan_allows_charge() {
        let cfg = config();

        // PV charge allowed: full rated charge power.
        let fx = Fixture::new(10000.0, 0.0, 0.0, true, 0.0);
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.charge_limit_w, 11674.0);

        // Grid charge allowed: the plan wants charging, so the
        // ceiling opens (grid charge itself stays warn-only).
        let fx = Fixture::new(10000.0, 0.0, 0.3, false, 0.0);
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.charge_limit_w, 11674.0);

        // No charge planned at all: battery idle.
        let fx = Fixture::new(10000.0, 0.5, 0.0, false, 0.0);
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.charge_limit_w, 0.0);
        assert_eq!(out.limits.discharge_limit_w, 5000.0);
    }

    #[test]
    fn charge_hysteresis_latch_stops_and_holds_near_soc_max() {
        let cfg = config();
        let fx = Fixture::new(10000.0, 0.0, 0.0, true, 0.0);
        let mut guard = Guard::new();

        // Sequence: allowed below the band, stops at the ceiling,
        // holds inside the band, releases only at the band edge.
        let steps: &[(f64, f64)] = &[
            (94.0, 11674.0), // below the band: charging allowed
            (95.0, 0.0),     // at the ceiling: charging stops
            (94.8, 0.0),     // inside the band: latch holds
            (94.6, 0.0),     // inside the band: latch holds
            (94.5, 11674.0), // at the band edge: charging resumes
            (95.2, 0.0),     // above the ceiling: stops again
            (94.4, 11674.0), // below the band: allowed
        ];
        for (soc_pct, expected_w) in steps {
            let out = limits_of(&mut guard, &fx.active(), *soc_pct, at(10, 9, 0), &cfg);
            assert_eq!(
                out.limits.charge_limit_w, *expected_w,
                "SoC {soc_pct} % must give {expected_w} W"
            );
        }
    }

    #[test]
    fn charge_latch_resets_when_the_plan_forbids_charge() {
        let cfg = config();
        let charging = Fixture::new(10000.0, 0.0, 0.0, true, 0.0);
        let idle = Fixture::new(10000.0, 0.0, 0.0, false, 0.0);
        let mut guard = Guard::new();

        // Stop charging near the ceiling.
        limits_of(&mut guard, &charging.active(), 96.0, at(10, 9, 0), &cfg);

        // A slot without any charge resets the latch.
        limits_of(&mut guard, &idle.active(), 96.0, at(10, 9, 0), &cfg);

        // Back inside the band: charging is allowed again.
        let out = limits_of(&mut guard, &charging.active(), 94.8, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.charge_limit_w, 11674.0);
    }

    #[test]
    fn discharge_stops_at_the_soc_floor() {
        let cfg = config();
        let fx = Fixture::new(10000.0, 0.5, 0.0, false, 0.0);

        for (soc_pct, expected_w) in [(15.0, 0.0), (14.0, 0.0), (15.1, 5000.0)] {
            let mut guard = Guard::new();
            let out = limits_of(&mut guard, &fx.active(), soc_pct, at(10, 9, 0), &cfg);
            assert_eq!(
                out.limits.discharge_limit_w, expected_w,
                "SoC {soc_pct} % must give {expected_w} W"
            );
        }
    }

    #[test]
    fn stale_soc_zeroes_both_ceilings_and_warns() {
        let cfg = config();
        let fx = Fixture::new(10000.0, 0.5, 0.0, true, 0.0);

        // Age exactly at the limit: still fresh.
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 5, 0), &cfg);
        assert_eq!(out.limits.discharge_limit_w, 5000.0);
        assert!(out.warnings.is_empty());

        // One second older: stale, both ceilings zero, one warning.
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 4, 59), &cfg);
        assert_eq!(out.limits, ControlLimits::idle());
        assert_eq!(
            out.warnings,
            vec![GuardWarning::SoCStale {
                age_s: 301,
                max_age_s: 300
            }]
        );

        // A fresh valid SoC resumes normal guarding.
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.discharge_limit_w, 5000.0);
        assert!(out.warnings.is_empty());
    }

    #[test]
    fn invalid_soc_zeroes_both_ceilings_and_warns() {
        let cfg = config();
        let fx = Fixture::new(10000.0, 0.5, 0.0, true, 0.0);

        // 0 % and 100 % are valid values.
        for soc_pct in [0.0, 100.0] {
            let mut guard = Guard::new();
            let out = limits_of(&mut guard, &fx.active(), soc_pct, at(10, 9, 0), &cfg);
            assert!(out.warnings.is_empty(), "SoC {soc_pct} % must be valid");
        }

        for soc_pct in [-1.0, 100.1, f64::NAN, f64::INFINITY] {
            let mut guard = Guard::new();
            let out = limits_of(&mut guard, &fx.active(), soc_pct, at(10, 9, 0), &cfg);
            assert_eq!(
                out.limits,
                ControlLimits::idle(),
                "SoC {soc_pct} % must zero both ceilings"
            );
            assert!(
                out.warnings
                    .iter()
                    .any(|w| matches!(w, GuardWarning::SoCInvalid { .. })),
                "SoC {soc_pct} % must raise SoCInvalid"
            );
        }
    }

    #[test]
    fn stale_soc_keeps_the_charge_latch() {
        let cfg = config();
        let fx = Fixture::new(10000.0, 0.0, 0.0, true, 0.0);
        let mut guard = Guard::new();

        // Stop charging near the ceiling.
        limits_of(&mut guard, &fx.active(), 96.0, at(10, 9, 0), &cfg);

        // A stale sample zeroes the limits but keeps the latch.
        let out = limits_of(&mut guard, &fx.active(), 96.0, at(10, 0, 0), &cfg);
        assert_eq!(out.limits, ControlLimits::idle());

        // An invalid sample also keeps the latch (same early return path).
        let out = limits_of(&mut guard, &fx.active(), 150.0, at(10, 3, 0), &cfg);
        assert_eq!(out.limits, ControlLimits::idle());
        assert!(out
            .warnings
            .iter()
            .any(|w| matches!(w, GuardWarning::SoCInvalid { .. })));

        // After recovery inside the band, the latch still holds.
        let out = limits_of(&mut guard, &fx.active(), 94.8, at(10, 9, 30), &cfg);
        assert_eq!(out.limits.charge_limit_w, 0.0);

        // Below the band: charging resumes.
        let out = limits_of(&mut guard, &fx.active(), 94.4, at(10, 9, 30), &cfg);
        assert_eq!(out.limits.charge_limit_w, 11674.0);
    }

    #[test]
    fn policy_warnings_fire_for_grid_charge_and_export() {
        let cfg = config();

        let fx = Fixture::new(10000.0, 0.0, 0.3, false, 0.0);
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(
            out.warnings,
            vec![GuardWarning::GridChargeRequested { factor: 0.3 }]
        );
        assert_eq!(out.limits.grid_charge_limit_w, None);

        let fx = Fixture::new(10000.0, 0.5, 0.0, false, 0.8);
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(
            out.warnings,
            vec![GuardWarning::ExportRequested { factor: 0.8 }]
        );
        // Export is warn-only: the discharge factor still applies.
        assert_eq!(out.limits.discharge_limit_w, 5000.0);
    }

    #[test]
    fn rated_and_grid_clamps_bound_the_ceilings() {
        let mut cfg = config();
        cfg.rated_discharge_power_w = 8000.0;
        cfg.grid_import_limit_w = 5000.0;

        // Discharge: factor 1.0 x 20000 W, clamped to 8000 W.
        let fx = Fixture::new(20000.0, 1.0, 0.0, false, 0.0);
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.discharge_limit_w, 8000.0);
        assert!(out
            .warnings
            .contains(&GuardWarning::DischargeClamped { limit_w: 8000.0 }));

        // Charge: rated 11674 W, clamped to the 5000 W import limit.
        let fx = Fixture::new(20000.0, 0.0, 0.0, true, 0.0);
        let mut guard = Guard::new();
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.charge_limit_w, 5000.0);
        assert!(out
            .warnings
            .contains(&GuardWarning::ChargeClamped { limit_w: 5000.0 }));
    }

    #[test]
    fn clamp_warnings_are_deduplicated_per_changed_value() {
        let mut cfg = config();
        cfg.rated_discharge_power_w = 8000.0;
        let clamped = Fixture::new(20000.0, 1.0, 0.0, false, 0.0);
        let unclamped = Fixture::new(20000.0, 0.25, 0.0, false, 0.0);
        let mut guard = Guard::new();

        // First clamped call: one warning.
        let out = limits_of(&mut guard, &clamped.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.discharge_limit_w, 8000.0);
        assert_eq!(
            out.warnings,
            vec![GuardWarning::DischargeClamped { limit_w: 8000.0 }]
        );

        // Same clamped value again: no new warning.
        let out = limits_of(&mut guard, &clamped.active(), 50.0, at(10, 9, 0), &cfg);
        assert!(out.warnings.is_empty());

        // Unclamped call: no warning, dedup state resets.
        let out = limits_of(&mut guard, &unclamped.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.discharge_limit_w, 5000.0);
        assert!(out.warnings.is_empty());

        // Clamped again with the same value: the reset means a new
        // warning fires once.
        let out = limits_of(&mut guard, &clamped.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(
            out.warnings,
            vec![GuardWarning::DischargeClamped { limit_w: 8000.0 }]
        );
    }

    #[test]
    fn clamp_warnings_compare_each_side_on_its_own() {
        let mut cfg = config();
        cfg.grid_import_limit_w = 5000.0;
        cfg.rated_discharge_power_w = 8000.0;
        let fx = Fixture::new(20000.0, 1.0, 0.0, true, 0.0);
        let mut guard = Guard::new();

        // Both sides clamp: two warnings.
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(out.limits.charge_limit_w, 5000.0);
        assert_eq!(out.limits.discharge_limit_w, 8000.0);
        assert_eq!(
            out.warnings,
            vec![
                GuardWarning::ChargeClamped { limit_w: 5000.0 },
                GuardWarning::DischargeClamped { limit_w: 8000.0 },
            ]
        );

        // Only the discharge clamp value changes: one warning, the
        // unchanged charge warning does not repeat.
        cfg.grid_export_limit_w = 6000.0;
        let out = limits_of(&mut guard, &fx.active(), 50.0, at(10, 9, 0), &cfg);
        assert_eq!(
            out.warnings,
            vec![GuardWarning::DischargeClamped { limit_w: 6000.0 }]
        );
    }

    #[test]
    fn guard_config_maps_every_field_from_the_config() {
        let text = r#"
[inverter]
device_definition_path = "assets/Sunsynk-3phase-device_definition.toml"
nominal_voltage_v = 400.0
rated_charge_power_w = 10000.0
rated_discharge_power_w = 9000.0

[grid]
import_limit_w = 7000.0
export_limit_w = 6000.0

[soc]
min_pct = 20.0
max_pct = 90.0
hysteresis_pct = 1.5
max_age_s = 120
"#;
        let cfg = Config::parse_str(text).expect("config must be valid");
        let guard_cfg = GuardConfig::from_config(&cfg);
        assert_eq!(guard_cfg.soc_min_pct, 20.0);
        assert_eq!(guard_cfg.soc_max_pct, 90.0);
        assert_eq!(guard_cfg.soc_hysteresis_pct, 1.5);
        assert_eq!(guard_cfg.soc_max_age_s, 120);
        assert_eq!(guard_cfg.rated_charge_power_w, 10000.0);
        assert_eq!(guard_cfg.rated_discharge_power_w, 9000.0);
        assert_eq!(guard_cfg.grid_import_limit_w, 7000.0);
        assert_eq!(guard_cfg.grid_export_limit_w, 6000.0);
    }
}
