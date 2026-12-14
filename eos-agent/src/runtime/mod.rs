//! The runtime control loop (design.md section 4).
//!
//! [`control_loop::ControlLoop`] holds the seams — device control,
//! plan source, EOS measurement push, time, shutdown — and runs the
//! loop: poll the device, push counters and SoC to EOS, resolve the
//! plan slot, guard it into **Limits**, apply them; release the
//! limits while the plan is missing or expired (ADR 0004).
//! [`build`] wires the real components from the configuration.

pub mod build;
pub mod clock;
pub mod control_loop;
pub mod status;
