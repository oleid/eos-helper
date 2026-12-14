//! The shared runtime status (design.md sections 4 and 6).
//!
//! The control loop publishes its state here; MQTT telemetry reads
//! a snapshot and publishes it. The loop writes the
//! whole [`AgentStatus`] once per tick, so a reader always sees one
//! consistent picture: `plan_stale`, the last applied **Limits**, the
//! EOS plan age, and the device failure state.

use std::sync::Mutex;

use crate::types::ControlLimits;

/// The mutable runtime state the loop publishes.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct AgentStatus {
    /// True while no active plan exists (missing or expired): the
    /// limits are released (hands-off, ADR 0004) and the `plan_stale`
    /// state is raised.
    pub plan_stale: bool,
    /// The last successfully applied limits, or `None` while the
    /// agent is in the hands-off state.
    pub last_limits: Option<ControlLimits>,
    /// Age of the EOS plan in seconds (now minus the plan
    /// generation time), or `None` while no plan is stored.
    pub plan_age_s: Option<i64>,
    /// The consecutive device read failures of the current streak.
    pub consecutive_poll_failures: u64,
    /// True while the device failure alarm is raised: the read
    /// failure streak is at least `poll_fail_alarm_s` old. A
    /// successful read does not clear the alarm at once: the alarm
    /// stays until one publish carried it, and the control loop
    /// clears it after that publish (design.md section 4).
    pub device_poll_alarm: bool,
}

/// One status snapshot for a reader: the mutable state plus the
/// read-only facts of the run.
#[derive(Debug, Clone, PartialEq)]
pub struct PublishedStatus {
    /// The run applies limits in read-only mode (shadow operation).
    pub read_only: bool,
    /// The mutable state of the last tick.
    pub status: AgentStatus,
}

/// The status surface shared between the control loop and MQTT readers.
///
/// The loop is the only writer and publishes once per tick; a
/// poisoned lock still holds a sound status, so the lock recovers
/// instead of failing the read (documented default).
#[derive(Debug)]
pub struct StatusShare {
    read_only: bool,
    current: Mutex<AgentStatus>,
}

impl StatusShare {
    /// A share for a run in `read_only` mode, with the initial state.
    pub fn new(read_only: bool) -> Self {
        Self {
            read_only,
            current: Mutex::new(AgentStatus::default()),
        }
    }

    /// Publish the state of one tick.
    pub fn publish(&self, status: AgentStatus) {
        let mut guard = self
            .current
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        *guard = status;
    }

    /// One consistent snapshot for a reader.
    pub fn snapshot(&self) -> PublishedStatus {
        let guard = self
            .current
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        PublishedStatus {
            read_only: self.read_only,
            status: guard.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_share_serves_the_state_of_the_last_publish() {
        let share = StatusShare::new(true);
        assert_eq!(
            share.snapshot(),
            PublishedStatus {
                read_only: true,
                status: AgentStatus::default(),
            }
        );

        let limits = ControlLimits {
            charge_limit_w: 5000.0,
            discharge_limit_w: 3000.0,
            grid_charge_limit_w: None,
        };
        share.publish(AgentStatus {
            plan_stale: false,
            last_limits: Some(limits.clone()),
            plan_age_s: Some(120),
            consecutive_poll_failures: 0,
            device_poll_alarm: false,
        });
        let snapshot = share.snapshot();
        assert!(snapshot.read_only);
        assert_eq!(snapshot.status.last_limits, Some(limits));
        assert_eq!(snapshot.status.plan_age_s, Some(120));
    }

    #[test]
    fn the_initial_state_is_not_stale_and_carries_no_limits() {
        let share = StatusShare::new(false);
        let snapshot = share.snapshot();
        assert!(!snapshot.read_only);
        assert!(!snapshot.status.plan_stale);
        assert_eq!(snapshot.status.last_limits, None);
        assert_eq!(snapshot.status.plan_age_s, None);
        assert_eq!(snapshot.status.consecutive_poll_failures, 0);
        assert!(!snapshot.status.device_poll_alarm);
    }
}
