//! Meter sources (design.md section 3.4).
//!
//! A [`MeterSource`] delivers one reading cycle as a
//! [`MeterSnapshot`](crate::types::MeterSnapshot). The design sketch
//! shows a narrower `read -> MeterCounters`; the implementation
//! tightens the trait to the full snapshot because every consumer
//! (EOS push, guard, MQTT) needs the same one reading cycle.
//! `CounterRegisters` reads the inverter's own cumulative registers —
//! no W-to-kWh integration anywhere (ADR 0003).

pub mod counter;

use crate::types::MeterSnapshot;

/// A source of meter readings (design.md section 3.4).
///
/// Like [`PlanSource`](crate::plan::PlanSource), the design sketch's
/// generic `Result` is tightened to `anyhow::Result`: this is a binary
/// crate and the runtime loop is the only caller (AGENTS.md).
#[async_trait::async_trait]
pub trait MeterSource {
    /// One reading cycle: counters, SoC, instantaneous watts, and the
    /// complete raw sensor set.
    ///
    /// An `Err` means the reading failed (device or config problem);
    /// the runtime loop logs it and retries on the next tick
    /// (design.md section 4). An invalid SoC (outside 0..=100) is not
    /// an error here: the snapshot carries it and the guard treats it
    /// as stale (design.md section 3.2).
    async fn read_snapshot(&mut self) -> anyhow::Result<MeterSnapshot>;
}
