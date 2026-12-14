//! Normalized plan types (design.md section 3.3).
//!
//! A [`Plan`] is the time-indexed result of one OHMRAKEL42 run:
//! slots per device plus the device limits needed to interpret them.
//! The EOS adapter (a later part) is the only plan source in Phase 1;
//! normalization happens exactly once, so first-slot handling, expiry
//! and guard inputs are source-agnostic.

use chrono::{DateTime, FixedOffset, TimeDelta};
use thiserror::Error;

pub mod eos;
pub mod guard;

/// A source of plans (design.md section 3.3).
///
/// The design sketch shows a generic `Result`; this crate tightens it
/// to `anyhow::Result` — the binary propagates errors with anyhow
/// (AGENTS.md), and a plan source has one caller: the runtime loop.
#[async_trait::async_trait]
pub trait PlanSource: Send {
    /// The current plan, or `None` when no plan exists yet (404
    /// before the first run). A fetch or parse error is an `Err`;
    /// the caller then keeps the previous plan state (design.md
    /// section 4). Implementations must not block longer than a few
    /// seconds.
    async fn current_plan(&mut self) -> anyhow::Result<Option<Plan>>;
}

/// Identity of a plan source, e.g. `"ohmrakel42@<id>"`.
pub type PlanId = String;

/// Normalized, plan-source-independent plan.
#[derive(Debug, Clone, PartialEq)]
pub struct Plan {
    /// Identity of the plan source.
    pub source: PlanId,
    /// Time the plan was generated (UTC-normalised).
    pub generated_at: DateTime<FixedOffset>,
    /// Start of slot 0 (UTC-normalised).
    pub start: DateTime<FixedOffset>,
    /// Length of one slot (900 s or 3600 s).
    pub interval: TimeDelta,
    /// Share of slot 0 that is still ahead, 0..1. Phase 1 uses the
    /// slot factors as-is (design.md section 11); the fraction does
    /// not shift slot boundaries.
    pub first_slot_fraction: f64,
    /// End of the control horizon: `start + n_slots * interval`.
    /// At or after this time the plan is expired (ADR 0004).
    pub valid_until: DateTime<FixedOffset>,
    /// Warnings that arrived with the plan.
    pub warnings: Vec<PlanWarning>,
    /// Storage devices of the plan. Phase 1: exactly one device.
    pub devices: Vec<StorageDevicePlan>,
}

/// A warning that arrived with a plan.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PlanWarning {
    /// The plan holds no SoC at planning time; `initial_soc_pct` is
    /// then not truth (design.md section 3.2).
    BatterySocMissing,
    /// A warning the agent does not know yet; kept as "code: text".
    Unknown(String),
}

/// Limits and slots of one storage device in a plan.
#[derive(Debug, Clone, PartialEq)]
pub struct StorageDevicePlan {
    /// Device id, e.g. `"battery1"`.
    pub device_id: String,
    /// Usable battery capacity in watt hours.
    pub capacity_wh: f64,
    /// SoC at planning time, in percent. Not truth: the agent's own
    /// pushed SoC is the only SoC the guard uses.
    pub initial_soc_pct: f64,
    /// Lowest planned SoC, in percent. Not re-applied by the guard
    /// (design.md section 3.2).
    pub min_soc_pct: f64,
    /// Charge ceiling from `storage_limits`, in watts.
    pub max_charge_w: f64,
    /// Discharge ceiling from `storage_limits`, in watts.
    pub max_discharge_w: f64,
    /// Time-indexed slots of the device.
    pub slots: Vec<DeviceSlot>,
}

/// One fixed-duration time bucket of a plan.
#[derive(Debug, Clone, PartialEq)]
pub struct DeviceSlot {
    /// Start of the slot (UTC-normalised).
    pub start: DateTime<FixedOffset>,
    /// 0..1 factor of `max_discharge_w`; the guard turns the factor
    /// into watts at the last moment.
    pub discharge_ceiling: f64,
    /// 0..1 factor; Phase 1: warn-only (ADR 0007).
    pub grid_charge: f64,
    /// PV charging allowed (0/1 in the EOS plan).
    pub pv_charge: bool,
    /// 0..1 factor; Phase 1: warn-only (ADR 0007).
    pub export: f64,
}

/// Errors of the slot-grid derivation.
#[derive(Debug, Error)]
pub enum PlanError {
    #[error("plan interval must be greater than zero")]
    InvalidInterval,

    #[error("plan must hold at least one slot")]
    NoSlots,

    #[error("first_slot_fraction must be within [0.0, 1.0], got {0}")]
    InvalidFirstSlotFraction(f64),

    #[error("slot times overflow the representable time range")]
    TimeOverflow,
}

/// The slot grid derived from plan start, interval and slot count.
#[derive(Debug, Clone, PartialEq)]
pub struct SlotGrid {
    /// Start time of every slot, in slot order.
    pub starts: Vec<DateTime<FixedOffset>>,
    /// End of the control horizon.
    pub valid_until: DateTime<FixedOffset>,
}

/// Derives slot start times and the end of the control horizon.
///
/// Slot k starts at `start + k * interval`;
/// `valid_until = start + n_slots * interval` (design.md section 3.3).
/// `first_slot_fraction` does not shift slot boundaries: Phase 1 uses
/// the slot factors as-is (design.md section 11). This function only
/// checks that the fraction is in range, so the plan parser (a later
/// part) gets one tested place that checks the plan time inputs.
pub fn derive_slot_grid(
    start: DateTime<FixedOffset>,
    interval: TimeDelta,
    n_slots: usize,
    first_slot_fraction: f64,
) -> Result<SlotGrid, PlanError> {
    if interval <= TimeDelta::zero() {
        return Err(PlanError::InvalidInterval);
    }
    if n_slots == 0 {
        return Err(PlanError::NoSlots);
    }
    // The EOS range includes 0.0 (the first slot may already be
    // fully past); NaN is not in any range, so NaN is rejected too.
    if !(0.0..=1.0).contains(&first_slot_fraction) {
        return Err(PlanError::InvalidFirstSlotFraction(first_slot_fraction));
    }
    let mut starts = Vec::with_capacity(n_slots);
    let mut cursor = start;
    for _ in 0..n_slots {
        starts.push(cursor);
        cursor = cursor
            .checked_add_signed(interval)
            .ok_or(PlanError::TimeOverflow)?;
    }
    Ok(SlotGrid {
        starts,
        valid_until: cursor,
    })
}

/// The resolved slot the guard consumes: one device slot, its device,
/// and the share of the slot that is still ahead (0..1, computed from
/// the clock time passed in — the type itself reads no clock).
#[derive(Debug, Clone, Copy)]
pub struct ActiveSlot<'a> {
    /// The device the slot belongs to; carries the watt limits.
    pub device: &'a StorageDevicePlan,
    /// The slot itself.
    pub slot: &'a DeviceSlot,
    /// Share of the slot that is still ahead at the resolve time.
    /// Phase 1 uses the slot factors as-is (design.md section 11),
    /// so the runtime does not read it yet; the slot-resolution
    /// tests assert it.
    #[allow(dead_code)]
    pub remaining_fraction: f64,
}

/// Why a plan is rejected before it reaches the guard.
#[derive(Debug, Error)]
pub enum PlanRejection {
    #[error("plan holds no storage device")]
    NoDevices,

    #[error("plan holds {count} storage devices; phase 1 supports exactly one")]
    TooManyDevices { count: usize },

    #[error("plan holds no device '{device_id}'")]
    UnknownDevice { device_id: String },
}

/// Phase 1 precondition (design.md section 3.2): the plan must hold
/// exactly one device that matches the configured device id. On
/// rejection the caller keeps the previous plan state; the rejection
/// carries the reason for the warning log.
pub fn require_single_device<'a>(
    plan: &'a Plan,
    device_id: &str,
) -> Result<&'a StorageDevicePlan, PlanRejection> {
    if plan.devices.is_empty() {
        return Err(PlanRejection::NoDevices);
    }
    if plan.devices.len() > 1 {
        return Err(PlanRejection::TooManyDevices {
            count: plan.devices.len(),
        });
    }
    let device = &plan.devices[0];
    if device.device_id != device_id {
        return Err(PlanRejection::UnknownDevice {
            device_id: device_id.to_string(),
        });
    }
    Ok(device)
}

impl Plan {
    /// The active slot for one device at time `now`, or `None` when no
    /// slot is active: the device id is unknown, `now` is before the
    /// first slot, or the plan is expired (`now >= valid_until`,
    /// ADR 0004). Slot intervals are half-open:
    /// `slot.start <= now < slot.start + interval`.
    pub fn active_slot(
        &self,
        device_id: &str,
        now: DateTime<FixedOffset>,
    ) -> Option<ActiveSlot<'_>> {
        if now >= self.valid_until || self.interval <= TimeDelta::zero() {
            return None;
        }
        let device = self.devices.iter().find(|d| d.device_id == device_id)?;
        let interval_ms = self.interval.num_milliseconds();
        for slot in &device.slots {
            let end = slot.start.checked_add_signed(self.interval)?;
            if slot.start <= now && now < end {
                let remaining_fraction = (end - now).num_milliseconds() as f64 / interval_ms as f64;
                return Some(ActiveSlot {
                    device,
                    slot,
                    remaining_fraction,
                });
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use chrono::TimeZone;

    fn utc() -> FixedOffset {
        FixedOffset::east_opt(0).expect("UTC offset must exist")
    }

    fn at(year: i32, month: u32, day: u32, hour: u32, minute: u32) -> DateTime<FixedOffset> {
        utc()
            .with_ymd_and_hms(year, month, day, hour, minute, 0)
            .unwrap()
    }

    fn at_with_seconds(hour: u32, minute: u32, second: u32) -> DateTime<FixedOffset> {
        utc()
            .with_ymd_and_hms(2026, 12, 12, hour, minute, second)
            .unwrap()
    }

    fn slot(start: DateTime<FixedOffset>) -> DeviceSlot {
        DeviceSlot {
            start,
            discharge_ceiling: 0.5,
            grid_charge: 0.0,
            pv_charge: false,
            export: 0.0,
        }
    }

    fn device(id: &str, starts: Vec<DateTime<FixedOffset>>) -> StorageDevicePlan {
        StorageDevicePlan {
            device_id: id.to_string(),
            capacity_wh: 10000.0,
            initial_soc_pct: 50.0,
            min_soc_pct: 10.0,
            max_charge_w: 11674.0,
            max_discharge_w: 11674.0,
            slots: starts.into_iter().map(slot).collect(),
        }
    }

    /// A plan with `n_slots` one-hour slots for device `battery1`,
    /// starting 2026-12-12 10:00 UTC.
    fn plan(n_slots: usize) -> Plan {
        let start = at(2026, 12, 12, 10, 0);
        let interval = TimeDelta::hours(1);
        let grid = derive_slot_grid(start, interval, n_slots, 1.0).expect("grid must derive");
        Plan {
            source: "ohmrakel42@test".to_string(),
            generated_at: start,
            start,
            interval,
            first_slot_fraction: 1.0,
            valid_until: grid.valid_until,
            warnings: Vec::new(),
            devices: vec![device("battery1", grid.starts)],
        }
    }

    #[test]
    fn slot_grid_derives_starts_and_valid_until() {
        let start = at(2026, 12, 12, 10, 0);
        let grid = derive_slot_grid(start, TimeDelta::hours(1), 3, 0.7).expect("grid must derive");
        assert_eq!(
            grid.starts,
            vec![
                at(2026, 12, 12, 10, 0),
                at(2026, 12, 12, 11, 0),
                at(2026, 12, 12, 12, 0),
            ]
        );
        assert_eq!(grid.valid_until, at(2026, 12, 12, 13, 0));
    }

    #[test]
    fn slot_grid_rejects_bad_inputs() {
        let start = at(2026, 12, 12, 10, 0);
        assert!(matches!(
            derive_slot_grid(start, TimeDelta::zero(), 1, 1.0),
            Err(PlanError::InvalidInterval)
        ));
        assert!(matches!(
            derive_slot_grid(start, TimeDelta::hours(-1), 1, 1.0),
            Err(PlanError::InvalidInterval)
        ));
        assert!(matches!(
            derive_slot_grid(start, TimeDelta::hours(1), 0, 1.0),
            Err(PlanError::NoSlots)
        ));
        for fraction in [-0.1, 1.5, f64::NAN] {
            assert!(
                matches!(
                    derive_slot_grid(start, TimeDelta::hours(1), 1, fraction),
                    Err(PlanError::InvalidFirstSlotFraction(_))
                ),
                "fraction {fraction} must be rejected"
            );
        }
    }

    #[test]
    fn slot_grid_accepts_a_zero_first_slot_fraction() {
        // The EOS range includes 0.0 because the first slot may have
        // already passed.
        let start = at(2026, 12, 12, 10, 0);
        let grid = derive_slot_grid(start, TimeDelta::hours(1), 2, 0.0).expect("grid must derive");
        assert_eq!(grid.starts.len(), 2);
        assert_eq!(grid.valid_until, at(2026, 12, 12, 12, 0));
    }

    #[test]
    fn slot_grid_rejects_time_overflow() {
        // 262142-12-31 is the latest date chrono can hold; one day
        // further overflows.
        let start = at(262142, 12, 31, 0, 0);
        assert!(matches!(
            derive_slot_grid(start, TimeDelta::days(1), 2, 1.0),
            Err(PlanError::TimeOverflow)
        ));
    }

    #[test]
    fn active_slot_finds_the_slot_and_remaining_fraction() {
        let p = plan(3);
        // Mid-slot: half of the hour is still ahead.
        let active = p
            .active_slot("battery1", at(2026, 12, 12, 11, 30))
            .expect("slot must be active");
        assert_eq!(active.slot.start, at(2026, 12, 12, 11, 0));
        assert!((active.remaining_fraction - 0.5).abs() < 1e-9);
        // Start of slot 0: the whole slot is ahead.
        let active = p
            .active_slot("battery1", at(2026, 12, 12, 10, 0))
            .expect("slot must be active");
        assert_eq!(active.remaining_fraction, 1.0);
        // One second before the slot end: slot 1 is still active.
        let active = p
            .active_slot("battery1", at_with_seconds(11, 59, 59))
            .expect("slot must be active");
        assert_eq!(active.slot.start, at(2026, 12, 12, 11, 0));
    }

    #[test]
    fn active_slot_is_none_outside_the_plan_window() {
        let p = plan(3);
        // Before the first slot.
        assert!(p.active_slot("battery1", at(2026, 12, 12, 9, 59)).is_none());
        // At and after valid_until: the plan is expired (ADR 0004).
        assert!(p.active_slot("battery1", at(2026, 12, 12, 13, 0)).is_none());
        assert!(p.active_slot("battery1", at(2026, 12, 12, 14, 0)).is_none());
        // Unknown device.
        assert!(p.active_slot("other", at(2026, 12, 12, 10, 30)).is_none());
    }

    #[test]
    fn single_device_precondition_accepts_the_configured_device() {
        let p = plan(1);
        let device = require_single_device(&p, "battery1").expect("plan must be accepted");
        assert_eq!(device.device_id, "battery1");
    }

    #[test]
    fn single_device_precondition_rejects_other_plans() {
        let empty = Plan {
            devices: Vec::new(),
            ..plan(1)
        };
        assert!(matches!(
            require_single_device(&empty, "battery1"),
            Err(PlanRejection::NoDevices)
        ));

        let two_devices = Plan {
            devices: vec![
                device("battery1", vec![at(2026, 12, 12, 10, 0)]),
                device("battery2", vec![at(2026, 12, 12, 10, 0)]),
            ],
            ..plan(1)
        };
        assert!(matches!(
            require_single_device(&two_devices, "battery1"),
            Err(PlanRejection::TooManyDevices { count: 2 })
        ));

        let other_id = Plan {
            devices: vec![device("battery2", vec![at(2026, 12, 12, 10, 0)])],
            ..plan(1)
        };
        assert!(matches!(
            require_single_device(&other_id, "battery1"),
            Err(PlanRejection::UnknownDevice { device_id }) if device_id == "battery1"
        ));
    }
}
