//! Time and sleep abstractions for the control loop.
//!
//! The loop reads the time and waits through these traits, so tests
//! control both: a fake clock moves without waiting, and a fake
//! sleeper records the requested durations instead of sleeping. The
//! production implementations use the system clock and `tokio::sleep`.

use std::time::Duration;

use async_trait::async_trait;

/// The current time, in whole seconds since the Unix epoch (UTC).
pub trait Clock: Send + Sync {
    /// The current time as Unix seconds.
    fn now_unix(&self) -> i64;
}

/// The production clock: `chrono::Utc::now`.
pub struct SystemClock;

impl Clock for SystemClock {
    fn now_unix(&self) -> i64 {
        chrono::Utc::now().timestamp()
    }
}

/// Waits for a duration without busy work.
#[async_trait]
pub trait Sleeper: Send + Sync {
    /// Sleep for `duration`. An `Err` ends the loop cleanly; the
    /// production [`SystemSleeper`] never returns `Err`, tests use the
    /// error to stop the loop after a fixed number of waits.
    async fn sleep(&self, duration: Duration) -> anyhow::Result<()>;
}

/// The production sleeper: `tokio::sleep`.
pub struct SystemSleeper;

#[async_trait]
impl Sleeper for SystemSleeper {
    async fn sleep(&self, duration: Duration) -> anyhow::Result<()> {
        tokio::time::sleep(duration).await;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_system_clock_reports_unix_seconds() {
        let now = SystemClock.now_unix();
        // After 2024-01-01T00:00:00Z.
        assert!(now > 1_704_067_200, "clock must report Unix seconds: {now}");
    }
}
