//! Device control (design.md section 3.1): the last line of defence.
//!
//! The control side owns the unit conversion (watts to amps) and the
//! hardware truth; it knows nothing about plans (ADR 0001: the agent
//! speaks **Limits**, never commands).
//!
//! # Reading path
//!
//! A [`DeviceControl`] also answers `read_snapshot`. To keep one
//! reading path, [`soc_managed::SocManagedInverter`] wraps a
//! [`MeterSource`](crate::modbus::MeterSource) and delegates the read:
//! the same device reading serves the snapshot consumers (EOS push,
//! guard, MQTT) and the control side. The reading logic lives in
//! `modbus/`, not here.

pub mod soc_managed;

use crate::types::{ControlLimits, MeterSnapshot};

/// Applies the permission limits to the inverter (design.md section
/// 3.1).
///
/// The generic `Result` of the design sketch is tightened to
/// `anyhow::Result`, like [`MeterSource`](crate::modbus::MeterSource):
/// this is a binary crate and the runtime loop is the only caller
/// (AGENTS.md). An `Err` from a write carries the context; the
/// runtime loop decides when to retry.
#[async_trait::async_trait]
pub trait DeviceControl: Send {
    /// One Modbus read cycle: counters, instantaneous watts, SoC.
    async fn read_snapshot(&mut self) -> anyhow::Result<MeterSnapshot>;

    /// Idempotent reconciliation of the permission limits: watts to
    /// amps with a conservative floor, hard clamp to
    /// `max_register_current_a`, deadband over the limit triple, and
    /// read-only mode (log instead of write).
    async fn apply_limits(&mut self, limits: ControlLimits) -> anyhow::Result<()>;

    /// Release the limits to the unrestricted defaults and write
    /// nothing further until the next `apply_limits` (ADR 0004). Used
    /// on plan expiry and shutdown; idempotent — a second call in the
    /// same state writes nothing.
    async fn hands_off(&mut self) -> anyhow::Result<()>;
}
