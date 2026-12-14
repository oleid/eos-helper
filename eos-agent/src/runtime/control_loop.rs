//! The runtime control loop (design.md section 4).
//!
//! One loop drives the whole agent:
//!
//! 1. **Plan poll** (every `plan_poll_interval_s`): fetch the current
//!    plan; a fetch error or `None` keeps the previous plan state; a
//!    plan that fails the single-device precondition is rejected and
//!    the previous plan stays (design.md section 3.2).
//! 2. **Device poll** (every `poll_interval`): one snapshot read. A
//!    read failure skips the whole tick — no push, no guard, no
//!    apply — and counts into the failure streak; a streak at least
//!    `poll_fail_alarm_s` old raises the device failure alarm
//!    (design.md section 4).
//! 3. **EOS push**: the counters and the SoC of every successful
//!    read; a push failure is logged and retried on the next tick,
//!    never fatal.
//! 4. **Guard and apply**: an active plan slot goes through the pure
//!    [`Guard`] into `apply_limits`, called unconditionally every
//!    tick (a restart re-asserts the limits; the device deadband
//!    skips unchanged writes). No active plan or an expired one
//!    (`now >= valid_until`, ADR 0004) triggers `hands_off` and the
//!    `plan_stale` transition, logged once per transition.
//! 5. **MQTT telemetry**: after each successful read tick the loop
//!    publishes the snapshot state and the agent status (design.md
//!    sections 4 and 6); a publish failure is logged and retried on
//!    the next tick, never fatal.
//!
//! **Shutdown**: SIGTERM/SIGINT releases the limits (`hands_off`)
//! and exits cleanly.
//!
//! Time and waits go through [`Clock`] and [`Sleeper`]
//! (`runtime::clock`), so tests control time without real sleeps; the
//! shutdown signal is a seam too.

use std::sync::Arc;
use std::time::Duration;

use anyhow::Context;
use async_trait::async_trait;
use chrono::{DateTime, FixedOffset};
use tokio::sync::watch;

use crate::control::DeviceControl;
use crate::eos::measurement::EosMeasurementPusher;
use crate::plan::guard::{Guard, GuardConfig};
use crate::plan::{require_single_device, Plan, PlanSource};
use crate::runtime::clock::{Clock, Sleeper};
use crate::runtime::status::{AgentStatus, PublishedStatus, StatusShare};
use crate::types::MeterSnapshot;

/// The seam for the EOS measurement push (design.md section 3.5):
/// the loop pushes counters and SoC of every successful read; an
/// `Err` is logged with its context and retried on the next tick.
#[async_trait]
pub trait MeasurementPush: Send + Sync {
    /// Push the counters and the SoC of one snapshot.
    async fn push(&self, snapshot: &MeterSnapshot) -> anyhow::Result<()>;
}

#[async_trait]
impl MeasurementPush for EosMeasurementPusher {
    async fn push(&self, snapshot: &MeterSnapshot) -> anyhow::Result<()> {
        EosMeasurementPusher::push(self, snapshot).await
    }
}

/// The seam for the MQTT telemetry (design.md sections 4 and 6):
/// after each successful read tick the loop publishes the snapshot
/// state and the agent status. An `Err` is logged with its context
/// and the publish is retried on the next tick — never fatal.
#[async_trait]
pub trait TelemetryPublisher: Send + Sync {
    /// Publish the state and the status of one successful tick. The
    /// implementation runs the Home Assistant discovery once at
    /// startup (its own concern).
    async fn publish_tick(
        &self,
        snapshot: &MeterSnapshot,
        status: &PublishedStatus,
    ) -> anyhow::Result<()>;

    /// Publish the status only, without a snapshot state: the loop
    /// uses it on error ticks when the alarm state changed (design.md
    /// section 4). The state topic keeps the last successful
    /// snapshot: no fresh read exists.
    async fn publish_status_only(&self, status: &PublishedStatus) -> anyhow::Result<()>;
}

/// The shutdown signal seam (design.md section 4): the loop exits
/// when the future resolves. Tests inject an immediate or a pending
/// signal.
#[async_trait]
pub trait ShutdownSignal: Send + Sync {
    /// Resolves when the process should shut down (SIGTERM/SIGINT).
    async fn wait(&self) -> anyhow::Result<()>;
}

/// The shutdown state: the signal listener sets it, the loop reads
/// it. The watch cell holds the state for the whole process, so a
/// signal that arrives at any time — even during a tick, when no
/// wait is active — is not lost.
struct ShutdownState {
    sender: watch::Sender<bool>,
    receiver: Arc<tokio::sync::Mutex<watch::Receiver<bool>>>,
}

impl Clone for ShutdownState {
    fn clone(&self) -> Self {
        Self {
            sender: self.sender.clone(),
            receiver: Arc::clone(&self.receiver),
        }
    }
}

impl ShutdownState {
    fn new() -> Self {
        let (sender, receiver) = watch::channel(false);
        Self {
            sender,
            receiver: Arc::new(tokio::sync::Mutex::new(receiver)),
        }
    }

    /// Mark the shutdown as received.
    fn received(&self) {
        if let Err(error) = self.sender.send(true) {
            // A send error means no receiver is left; the agent
            // stops anyway, so this is only a note, not an abort.
            log::debug!("no shutdown receiver is left: {error}");
        }
    }
}

/// The production shutdown signal: SIGINT (ctrl-c) or SIGTERM.
///
/// One process-wide listener task registers both signals once, at
/// startup, and holds the received state (design.md section 4).
/// Building a new listener per `wait()` call would lose a signal
/// that arrives while no wait is active: the tokio signal driver
/// consumes the event and drops it when no receiver is alive.
pub struct SystemShutdown {
    state: ShutdownState,
}

impl SystemShutdown {
    /// Start the process-wide signal listener; call it once, before
    /// the loop starts.
    pub fn start() -> anyhow::Result<Self> {
        let state = ShutdownState::new();
        tokio::spawn(signal_listener(state.clone()));
        Ok(Self { state })
    }
}

#[async_trait]
impl ShutdownSignal for SystemShutdown {
    async fn wait(&self) -> anyhow::Result<()> {
        // The persistent listener holds the state: a signal that
        // arrived at any earlier time ends the wait at once.
        let mut receiver = self.state.receiver.lock().await;
        loop {
            if *receiver.borrow_and_update() {
                return Ok(());
            }
            receiver
                .changed()
                .await
                .context("cannot watch the shutdown state")?;
        }
    }
}

/// One shutdown signal source (SIGINT or SIGTERM). `wait` ends when
/// the signal arrives; an `Err` reports a failed listener.
#[async_trait]
trait SignalSource: Send {
    /// Wait for one signal; `Err` means the listener registration
    /// failed.
    async fn wait(&mut self) -> std::io::Result<()>;
}

/// The SIGINT source: the tokio ctrl-c listener.
struct CtrlCSource;

#[async_trait]
impl SignalSource for CtrlCSource {
    async fn wait(&mut self) -> std::io::Result<()> {
        tokio::signal::ctrl_c().await
    }
}

/// The SIGTERM source: the tokio terminate-signal stream.
struct SigtermSource(tokio::signal::unix::Signal);

#[async_trait]
impl SignalSource for SigtermSource {
    async fn wait(&mut self) -> std::io::Result<()> {
        self.0.recv().await;
        Ok(())
    }
}

/// The listener task: it holds the SIGTERM and SIGINT registrations
/// for the whole process and marks the state when a signal arrives.
async fn signal_listener(state: ShutdownState) {
    use tokio::signal::unix::{signal, SignalKind};
    let sigterm = match signal(SignalKind::terminate()) {
        Ok(stream) => Some(SigtermSource(stream)),
        Err(error) => {
            log::error!("cannot listen for SIGTERM: {error}; only SIGINT ends the agent");
            None
        }
    };
    run_signal_listener(CtrlCSource, sigterm, state).await;
}

/// The listener core (a testable seam): it races the SIGINT and the
/// SIGTERM source. Any end of the race marks the shutdown: a signal
/// that arrived, or a listener that failed. When both listeners
/// fail, no signal can reach the agent: the state marks the shutdown
/// and the agent ends at once, and the loop releases the limits
/// before the exit. This is the fail-safe: an agent that cannot
/// stop must not run.
async fn run_signal_listener<SI: SignalSource, ST: SignalSource>(
    mut sigint: SI,
    mut sigterm: Option<ST>,
    state: ShutdownState,
) {
    let result = match sigterm.as_mut() {
        Some(sigterm) => tokio::select! {
            result = sigint.wait() => result,
            result = sigterm.wait() => result,
        },
        None => sigint.wait().await,
    };
    if let Err(error) = result {
        log::warn!("a shutdown signal listener failed: {error}; the agent ends now");
    }
    state.received();
}

/// The cadence knobs of the loop (design.md section 5).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoopSettings {
    /// Interval between two device poll ticks.
    pub poll_interval: Duration,
    /// Interval between two plan polls.
    pub plan_poll_interval: Duration,
    /// Sustained read failure age that raises the device failure
    /// alarm.
    pub poll_fail_alarm_s: u64,
}

/// The control loop: the component that holds the seams and runs the
/// loop logic of design.md section 4.
pub struct ControlLoop {
    device: Box<dyn DeviceControl>,
    plan_source: Box<dyn PlanSource>,
    push: Arc<dyn MeasurementPush>,
    /// The MQTT telemetry, `None` when `mqtt.enabled = false`.
    telemetry: Option<Arc<dyn TelemetryPublisher>>,
    guard: Guard,
    guard_config: GuardConfig,
    device_id: String,
    settings: LoopSettings,
    clock: Arc<dyn Clock>,
    sleeper: Arc<dyn Sleeper>,
    shutdown: Arc<dyn ShutdownSignal>,
    status: Arc<StatusShare>,

    // Loop state.
    /// The stored plan, `None` before the first accepted plan.
    plan: Option<Plan>,
    /// Unix time of the next plan poll.
    next_plan_poll_unix: i64,
    /// The consecutive device read failures of the current streak.
    poll_failures: u64,
    /// Unix time of the first failure of the current streak.
    first_fail_unix: Option<i64>,
    /// True while the device failure alarm is raised.
    poll_alarm_raised: bool,
    /// True while the agent is in the hands-off state (`plan_stale`).
    stale: bool,
    /// The last successfully applied limits, for the status.
    last_limits: Option<crate::types::ControlLimits>,
}

#[allow(clippy::too_many_arguments)]
impl ControlLoop {
    /// A loop over the seams, with the cadence from `settings` and
    /// the time/shutdown controls. The first plan poll is due
    /// immediately.
    pub fn new(
        device: Box<dyn DeviceControl>,
        plan_source: Box<dyn PlanSource>,
        push: Arc<dyn MeasurementPush>,
        telemetry: Option<Arc<dyn TelemetryPublisher>>,
        guard_config: GuardConfig,
        device_id: String,
        settings: LoopSettings,
        clock: Arc<dyn Clock>,
        sleeper: Arc<dyn Sleeper>,
        shutdown: Arc<dyn ShutdownSignal>,
        status: Arc<StatusShare>,
    ) -> Self {
        let next_plan_poll_unix = clock.now_unix();
        Self {
            device,
            plan_source,
            push,
            telemetry,
            guard: Guard::new(),
            guard_config,
            device_id,
            settings,
            clock,
            sleeper,
            shutdown,
            status,
            plan: None,
            next_plan_poll_unix,
            poll_failures: 0,
            first_fail_unix: None,
            poll_alarm_raised: false,
            stale: false,
            last_limits: None,
        }
    }

    /// The loop time as a UTC `DateTime`.
    fn now(&self) -> DateTime<FixedOffset> {
        let utc =
            DateTime::from_timestamp(self.clock.now_unix(), 0).unwrap_or(DateTime::UNIX_EPOCH);
        utc.fixed_offset()
    }

    /// Run the loop: one tick, wait, repeat. A `Sleeper` that ends
    /// with `Err` stops the loop (the test control); the shutdown
    /// signal releases the limits (`hands_off`) and exits cleanly
    /// (design.md section 4).
    pub async fn run(&mut self) -> anyhow::Result<()> {
        loop {
            self.tick().await;

            let sleeper = Arc::clone(&self.sleeper);
            let shutdown = Arc::clone(&self.shutdown);
            let poll_interval = self.settings.poll_interval;
            tokio::select! {
                result = sleeper.sleep(poll_interval) => {
                    if let Err(stop) = result {
                        log::debug!("control loop stopped: {stop:#}");
                        return Ok(());
                    }
                }
                result = shutdown.wait() => {
                    if let Err(signal_error) = result {
                        // The design asks for releasing the limits
                        // before exit; a broken shutdown signal must
                        // not leave the limits applied. The release
                        // runs best effort, then the error goes
                        // back: the exit stays an error.
                        log::warn!(
                            "the shutdown signal failed; the release runs best effort: {signal_error:#}"
                        );
                        self.release_on_shutdown().await;
                        return Err(signal_error).context("the shutdown signal failed");
                    }
                    log::info!("shutdown signal received; the limits are released before exit");
                    self.release_on_shutdown().await;
                    return Ok(());
                }
            }
        }
    }

    /// Release the limits on shutdown (best effort) and publish the
    /// state (design.md section 4). The release also runs when the
    /// shutdown signal failed: the limits go off before the exit.
    ///
    /// The published state claims "released" only when the release
    /// write succeeded. When it failed, the last limits stay in the
    /// status: the device may still hold them, so the status must
    /// not claim a release that did not happen (the error is
    /// logged, never swallowed).
    async fn release_on_shutdown(&mut self) {
        if let Err(error) = self.device.hands_off().await {
            log::error!("cannot release the limits on shutdown: {error:#}");
            self.publish_status(self.now());
            return;
        }
        // The published state must not contradict the device: the
        // limits are released.
        self.stale = true;
        self.last_limits = None;
        self.publish_status(self.now());
    }

    /// One loop cycle (design.md section 4). Every step handles its
    /// own failures, so a tick never aborts the loop.
    async fn tick(&mut self) {
        let now_unix = self.clock.now_unix();
        let now = self.now();

        // 1. Plan poll on its own cadence.
        if now_unix >= self.next_plan_poll_unix {
            self.poll_plan().await;
            let interval =
                i64::try_from(self.settings.plan_poll_interval.as_secs()).unwrap_or(i64::MAX);
            self.next_plan_poll_unix = now_unix.saturating_add(interval);
        }

        // 2. Device read: a failure skips the whole tick (no push,
        // no guard, no apply; the device stays within its last-known
        // limits) and feeds the failure streak.
        let snapshot = match self.device.read_snapshot().await {
            Ok(snapshot) => snapshot,
            Err(error) => {
                log::warn!(
                    "device read failed (consecutive failures: {}): {error:#}",
                    self.poll_failures + 1
                );
                let alarm_changed = self.record_poll_failure(now_unix);
                self.publish_status(now);
                // The alarm must reach MQTT even while the device
                // is down (design.md section 4): on the tick the
                // alarm state changes, only the status topic goes
                // out, with the alarm. The state topic keeps the
                // last successful snapshot: no fresh read exists.
                if alarm_changed {
                    if let Some(telemetry) = &self.telemetry {
                        let published_status = self.status.snapshot();
                        if let Err(error) = telemetry.publish_status_only(&published_status).await {
                            log::warn!(
                                "the alarm status publish failed; the alarm stays in the \
                                 status: {error:#}"
                            );
                        }
                    }
                }
                return;
            }
        };
        self.record_poll_success();

        // 3. EOS push: every tick, retry on failure, never fatal.
        if let Err(error) = self.push.push(&snapshot).await {
            log::warn!("measurement push failed; the next tick pushes again: {error:#}");
        }

        // 4. Guard and apply, or hands-off while the plan is missing
        // or expired (ADR 0004).
        let plan = self.plan.clone();
        let active = plan
            .as_ref()
            .and_then(|p| p.active_slot(&self.device_id, now));
        if let Some(slot) = active {
            let output = self
                .guard
                .limits(&slot, &snapshot.soc, now, &self.guard_config);
            for warning in &output.warnings {
                log::warn!("guard: {warning:?}");
            }
            // apply_limits runs unconditionally, even when the limits
            // are unchanged: a restart re-asserts (the device
            // deadband skips unchanged writes, design.md section 3.1).
            let applied = output.limits.clone();
            if let Err(error) = self.device.apply_limits(output.limits).await {
                log::error!("cannot apply the limits; the next tick applies again: {error:#}");
            } else {
                self.last_limits = Some(applied);
                if self.stale {
                    self.stale = false;
                    log::info!("an active plan is back; the limits are applied again");
                }
            }
        } else {
            // hands_off is idempotent: only the transition writes.
            // The stale state claims "released" only when the
            // release write succeeded: when it failed, the device
            // may still hold the last limits, so the status keeps
            // them (the same honesty rule as the shutdown release).
            if let Err(error) = self.device.hands_off().await {
                log::error!(
                    "cannot release the limits; the status keeps the last limits: {error:#}"
                );
            } else if !self.stale {
                self.stale = true;
                self.last_limits = None;
                log::warn!(
                    "plan_stale: no active plan (missing or expired); the limits are \
                     released (ADR 0004)"
                );
            }
        }

        self.publish_status(now);

        // 5. MQTT telemetry (design.md sections 4 and 6): the state
        // and the status of this tick, after each successful read.
        // The status is read after `publish_status`, so it carries
        // the result of this tick. A publish failure is logged and
        // retried on the next tick, never fatal.
        let mut published = true;
        if let Some(telemetry) = &self.telemetry {
            let published_status = self.status.snapshot();
            if let Err(error) = telemetry.publish_tick(&snapshot, &published_status).await {
                log::warn!("telemetry publish failed; the next tick publishes again: {error:#}");
                published = false;
            }
        }

        // The device failure alarm stays in the published status
        // until one publish carried it: the first publish after the
        // alarm tick shows `device_poll_alarm: true`, and only then
        // does the reset happen. A failed publish keeps the alarm
        // for the next tick. The shared status republishes the
        // cleared alarm, so no reader sees a stale value.
        if published && self.poll_alarm_raised {
            self.poll_alarm_raised = false;
            self.publish_status(now);
        }
    }

    /// One plan poll (design.md section 4): a fetch error or `None`
    /// keeps the previous plan; a plan that fails the single-device
    /// precondition is rejected and the previous plan stays.
    async fn poll_plan(&mut self) {
        match self.plan_source.current_plan().await {
            Err(error) => {
                log::warn!("plan poll failed; the previous plan is kept: {error:#}");
            }
            Ok(None) => {
                log::info!("EOS has no plan; the current plan state is kept");
            }
            Ok(Some(plan)) => {
                match require_single_device(&plan, &self.device_id) {
                    Err(rejection) => {
                        log::warn!("plan rejected; the previous plan is kept: {rejection}");
                    }
                    Ok(_) => {
                        // Log the plan warnings once per plan
                        // (identified by the generation time).
                        let fresh = self
                            .plan
                            .as_ref()
                            .is_none_or(|old| old.generated_at != plan.generated_at);
                        if fresh {
                            for warning in &plan.warnings {
                                log::warn!("plan warning: {warning:?}");
                            }
                            log::info!(
                                "plan '{}' accepted; valid until {}",
                                plan.source,
                                plan.valid_until
                            );
                        }
                        self.plan = Some(plan);
                    }
                }
            }
        }
    }

    /// Count one read failure into the streak and raise the device
    /// failure alarm when the streak reaches the configured age.
    /// The return value says whether the alarm state changed on this
    /// call (the alarm was newly raised): the loop uses it to publish
    /// the alarm status on its own (design.md section 4).
    fn record_poll_failure(&mut self, now_unix: i64) -> bool {
        self.poll_failures += 1;
        let first = *self.first_fail_unix.get_or_insert(now_unix);
        let age_unix = now_unix.saturating_sub(first);
        let mut alarm_changed = false;
        if !self.poll_alarm_raised {
            let alarm =
                u64::try_from(age_unix).is_ok_and(|age| age >= self.settings.poll_fail_alarm_s);
            if alarm {
                self.poll_alarm_raised = true;
                alarm_changed = true;
                log::error!(
                    "device failure alarm: the inverter reads have failed for {} s \
                     straight; the inverter keeps its last-known limits",
                    age_unix
                );
            }
        }
        alarm_changed
    }

    /// A successful read resets the failure streak. The alarm
    /// survives this call: it stays in the published status until
    /// one publish carried it (see `tick`).
    fn record_poll_success(&mut self) {
        if self.poll_failures > 0 {
            log::info!(
                "device read recovered after {} consecutive failures",
                self.poll_failures
            );
        }
        self.poll_failures = 0;
        self.first_fail_unix = None;
    }

    /// Publish the current state for MQTT readers.
    fn publish_status(&self, now: DateTime<FixedOffset>) {
        // A future-dated plan (clock skew) must not show a
        // negative age.
        let plan_age_s = self
            .plan
            .as_ref()
            .map(|plan| (now - plan.generated_at).num_seconds().max(0));
        self.status.publish(AgentStatus {
            plan_stale: self.stale,
            // The hands-off state carries no applied limits.
            last_limits: self.last_limits.clone(),
            plan_age_s,
            consecutive_poll_failures: self.poll_failures,
            device_poll_alarm: self.poll_alarm_raised,
        });
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::plan::{derive_slot_grid, DeviceSlot, PlanWarning, StorageDevicePlan};
    use crate::telemetry::mqtt::{Identity, MqttPublisher, MqttTelemetry, QueuedPublisher};
    use crate::types::{ControlLimits, MeterCounters, RawSensors, SoCSample};
    use chrono::{TimeDelta, TimeZone, Utc};
    use std::collections::VecDeque;
    use std::sync::atomic::{AtomicBool, AtomicI64, AtomicUsize, Ordering};
    use std::sync::Mutex;

    /// 2026-12-12T10:00:00Z, the fixed test epoch.
    fn base_unix() -> i64 {
        Utc.with_ymd_and_hms(2026, 12, 12, 10, 0, 0)
            .single()
            .expect("the test epoch must exist")
            .timestamp()
    }

    fn at(unix: i64) -> DateTime<FixedOffset> {
        DateTime::from_timestamp(unix, 0)
            .expect("the test times must exist")
            .fixed_offset()
    }

    fn snapshot(soc_pct: f64, taken_unix: i64) -> MeterSnapshot {
        MeterSnapshot {
            counters: MeterCounters {
                grid_import_kwh: 1000.0,
                grid_export_kwh: 2000.0,
                load_kwh: 3000.0,
                pv_production_kwh: 4000.0,
            },
            soc: SoCSample {
                soc_pct,
                taken_at: at(taken_unix),
            },
            pv_w: None,
            load_w: None,
            grid_w: None,
            battery_w: None,
            taken_at: at(taken_unix),
            sensors: RawSensors::new(),
        }
    }

    /// One device with `n_slots` one-hour slots starting at
    /// `start_unix`.
    fn plan(start_unix: i64, n_slots: usize, device_id: &str) -> Plan {
        let start = at(start_unix);
        let interval = TimeDelta::hours(1);
        let grid = derive_slot_grid(start, interval, n_slots, 1.0).expect("grid must derive");
        let slots = grid
            .starts
            .iter()
            .map(|start| DeviceSlot {
                start: *start,
                discharge_ceiling: 0.5,
                grid_charge: 0.0,
                pv_charge: true,
                export: 0.0,
            })
            .collect();
        Plan {
            source: "ohmrakel42@test".to_string(),
            generated_at: start,
            start,
            interval,
            first_slot_fraction: 1.0,
            valid_until: grid.valid_until,
            warnings: vec![PlanWarning::BatterySocMissing],
            devices: vec![StorageDevicePlan {
                device_id: device_id.to_string(),
                capacity_wh: 10000.0,
                initial_soc_pct: 0.0,
                min_soc_pct: 10.0,
                max_charge_w: 11674.0,
                max_discharge_w: 11674.0,
                slots,
            }],
        }
    }

    /// The limits the guard computes for the fixture plan at the
    /// base time with a fresh 50 % SoC: charge open at the rated
    /// power, discharge at the 0.5 slot factor.
    fn expected_limits() -> ControlLimits {
        ControlLimits {
            charge_limit_w: 11674.0,
            discharge_limit_w: 5837.0,
            grid_charge_limit_w: None,
        }
    }

    fn guard_config() -> GuardConfig {
        GuardConfig {
            soc_min_pct: 15.0,
            soc_max_pct: 95.0,
            soc_hysteresis_pct: 0.5,
            soc_max_age_s: 300,
            rated_charge_power_w: 11674.0,
            rated_discharge_power_w: 11674.0,
            grid_import_limit_w: 12000.0,
            grid_export_limit_w: 16000.0,
        }
    }

    // --- Fakes -----------------------------------------------------

    #[derive(Default)]
    struct DeviceState {
        script: VecDeque<anyhow::Result<MeterSnapshot>>,
        reads: usize,
        applied: Vec<ControlLimits>,
        hands_offs: usize,
        hands_off_fails: bool,
    }

    /// A fake device: a scripted read outcome per call, and a record
    /// of every apply and hands-off.
    #[derive(Clone, Default)]
    struct FakeDevice {
        state: Arc<Mutex<DeviceState>>,
    }

    impl FakeDevice {
        fn script(&self, script: Vec<anyhow::Result<MeterSnapshot>>) {
            self.state.lock().expect("lock").script = script.into();
        }
        fn reads(&self) -> usize {
            self.state.lock().expect("lock").reads
        }
        fn applied(&self) -> Vec<ControlLimits> {
            self.state.lock().expect("lock").applied.clone()
        }
        fn hands_offs(&self) -> usize {
            self.state.lock().expect("lock").hands_offs
        }
        fn set_hands_off_failing(&self, failing: bool) {
            self.state.lock().expect("lock").hands_off_fails = failing;
        }
    }

    #[async_trait]
    impl DeviceControl for FakeDevice {
        async fn read_snapshot(&mut self) -> anyhow::Result<MeterSnapshot> {
            let mut state = self.state.lock().expect("lock");
            state.reads += 1;
            state
                .script
                .pop_front()
                .unwrap_or_else(|| Err(anyhow::anyhow!("the read script is exhausted")))
        }
        async fn apply_limits(&mut self, limits: ControlLimits) -> anyhow::Result<()> {
            self.state.lock().expect("lock").applied.push(limits);
            Ok(())
        }
        async fn hands_off(&mut self) -> anyhow::Result<()> {
            let mut state = self.state.lock().expect("lock");
            state.hands_offs += 1;
            if state.hands_off_fails {
                return Err(anyhow::anyhow!("the release write fails"));
            }
            Ok(())
        }
    }

    /// A fake plan source: a scripted outcome per poll.
    #[derive(Clone, Default)]
    struct FakePlanSource {
        state: Arc<Mutex<PlanState>>,
    }

    #[derive(Default)]
    struct PlanState {
        script: VecDeque<anyhow::Result<Option<Plan>>>,
        polls: usize,
    }

    impl FakePlanSource {
        fn script(&self, script: Vec<anyhow::Result<Option<Plan>>>) {
            self.state.lock().expect("lock").script = script.into();
        }
        fn polls(&self) -> usize {
            self.state.lock().expect("lock").polls
        }
    }

    #[async_trait]
    impl PlanSource for FakePlanSource {
        async fn current_plan(&mut self) -> anyhow::Result<Option<Plan>> {
            let mut state = self.state.lock().expect("lock");
            state.polls += 1;
            // Without a script entry the source reports no plan.
            match state.script.pop_front() {
                Some(Ok(plan)) => Ok(plan),
                Some(Err(reason)) => Err(anyhow::anyhow!(reason)),
                None => Ok(None),
            }
        }
    }

    /// A fake pusher: records every push, can fail on demand.
    #[derive(Clone, Default)]
    struct FakePush {
        pushes: Arc<Mutex<Vec<MeterSnapshot>>>,
        failing: Arc<AtomicBool>,
    }

    impl FakePush {
        fn pushes(&self) -> usize {
            self.pushes.lock().expect("lock").len()
        }
        fn set_failing(&self, failing: bool) {
            self.failing.store(failing, Ordering::SeqCst);
        }
    }

    #[async_trait]
    impl MeasurementPush for FakePush {
        async fn push(&self, snapshot: &MeterSnapshot) -> anyhow::Result<()> {
            if self.failing.load(Ordering::SeqCst) {
                return Err(anyhow::anyhow!("EOS unreachable"));
            }
            self.pushes.lock().expect("lock").push(snapshot.clone());
            Ok(())
        }
    }

    /// A fake telemetry service: records every publish, can fail on
    /// demand.
    #[derive(Clone)]
    struct FakeTelemetry {
        records: Arc<Mutex<Vec<(MeterSnapshot, PublishedStatus)>>>,
        /// The status-only publishes (the error-tick alarm path).
        status_only: Arc<Mutex<Vec<PublishedStatus>>>,
        failing: Arc<AtomicBool>,
    }

    impl FakeTelemetry {
        fn records(&self) -> Vec<(MeterSnapshot, PublishedStatus)> {
            self.records.lock().expect("lock").clone()
        }
        fn status_only(&self) -> Vec<PublishedStatus> {
            self.status_only.lock().expect("lock").clone()
        }
        fn set_failing(&self, failing: bool) {
            self.failing.store(failing, Ordering::SeqCst);
        }
    }

    impl Default for FakeTelemetry {
        fn default() -> Self {
            Self {
                records: Arc::new(Mutex::new(Vec::new())),
                status_only: Arc::new(Mutex::new(Vec::new())),
                failing: Arc::new(AtomicBool::new(false)),
            }
        }
    }

    #[async_trait]
    impl TelemetryPublisher for FakeTelemetry {
        async fn publish_tick(
            &self,
            snapshot: &MeterSnapshot,
            status: &PublishedStatus,
        ) -> anyhow::Result<()> {
            if self.failing.load(Ordering::SeqCst) {
                return Err(anyhow::anyhow!("the broker is not reachable"));
            }
            self.records
                .lock()
                .expect("lock")
                .push((snapshot.clone(), status.clone()));
            Ok(())
        }

        async fn publish_status_only(&self, status: &PublishedStatus) -> anyhow::Result<()> {
            if self.failing.load(Ordering::SeqCst) {
                return Err(anyhow::anyhow!("the broker is not reachable"));
            }
            self.status_only.lock().expect("lock").push(status.clone());
            Ok(())
        }
    }

    /// A fixed clock the tests move by hand.
    struct TestClock {
        now: AtomicI64,
    }

    impl TestClock {
        fn new(start_unix: i64) -> Arc<Self> {
            Arc::new(Self {
                now: AtomicI64::new(start_unix),
            })
        }
        fn advance(&self, seconds: i64) {
            self.now.fetch_add(seconds, Ordering::SeqCst);
        }
    }

    impl Clock for TestClock {
        fn now_unix(&self) -> i64 {
            self.now.load(Ordering::SeqCst)
        }
    }

    /// A sleeper that allows a fixed number of sleeps and then ends
    /// the run with an error (the runner test control). The recorded
    /// waits live in a log the test owns, so the test can inspect
    /// them after the sleeper moved into the loop.
    struct FiniteSleeper {
        remaining: AtomicUsize,
        waits: Arc<Mutex<Vec<Duration>>>,
    }

    impl FiniteSleeper {
        fn new(ok_sleeps: usize, waits: Arc<Mutex<Vec<Duration>>>) -> Arc<Self> {
            Arc::new(Self {
                remaining: AtomicUsize::new(ok_sleeps),
                waits,
            })
        }
    }

    #[async_trait]
    impl Sleeper for FiniteSleeper {
        async fn sleep(&self, duration: Duration) -> anyhow::Result<()> {
            self.waits.lock().expect("lock").push(duration);
            let remaining = self.remaining.load(Ordering::SeqCst);
            if remaining > 0 {
                self.remaining.fetch_sub(1, Ordering::SeqCst);
                Ok(())
            } else {
                Err(anyhow::anyhow!("the test ends the run"))
            }
        }
    }

    /// A sleeper that never wakes: only the shutdown ends the run.
    struct PendingSleeper;

    #[async_trait]
    impl Sleeper for PendingSleeper {
        async fn sleep(&self, _duration: Duration) -> anyhow::Result<()> {
            std::future::pending::<()>().await;
            Ok(())
        }
    }

    /// A shutdown signal that fires immediately.
    struct ImmediateShutdown;

    #[async_trait]
    impl ShutdownSignal for ImmediateShutdown {
        async fn wait(&self) -> anyhow::Result<()> {
            Ok(())
        }
    }

    /// A shutdown signal that fails at once (the watch channel is
    /// broken, the listener died).
    struct FailingShutdown;

    #[async_trait]
    impl ShutdownSignal for FailingShutdown {
        async fn wait(&self) -> anyhow::Result<()> {
            Err(anyhow::anyhow!("the shutdown watch is broken"))
        }
    }

    /// A shutdown signal that never fires.
    struct NeverShutdown;

    #[async_trait]
    impl ShutdownSignal for NeverShutdown {
        async fn wait(&self) -> anyhow::Result<()> {
            std::future::pending::<()>().await;
            Ok(())
        }
    }

    // --- Harness ---------------------------------------------------

    struct Harness {
        device: FakeDevice,
        plan_source: FakePlanSource,
        push: FakePush,
        telemetry: FakeTelemetry,
        clock: Arc<TestClock>,
        status: Arc<StatusShare>,
        control: ControlLoop,
    }

    fn settings(alarm_s: u64) -> LoopSettings {
        LoopSettings {
            poll_interval: Duration::from_secs(60),
            plan_poll_interval: Duration::from_secs(60),
            poll_fail_alarm_s: alarm_s,
        }
    }

    fn harness(
        settings: LoopSettings,
        sleeper: Arc<dyn Sleeper>,
        shutdown: Arc<dyn ShutdownSignal>,
    ) -> Harness {
        let device = FakeDevice::default();
        let plan_source = FakePlanSource::default();
        let push = FakePush::default();
        let telemetry = FakeTelemetry::default();
        let clock = TestClock::new(base_unix());
        let status = Arc::new(StatusShare::new(true));
        let control = ControlLoop::new(
            Box::new(device.clone()),
            Box::new(plan_source.clone()),
            Arc::new(push.clone()),
            Some(Arc::new(telemetry.clone()) as Arc<dyn TelemetryPublisher>),
            guard_config(),
            "battery1".to_string(),
            settings,
            clock.clone(),
            sleeper,
            shutdown,
            status.clone(),
        );
        Harness {
            device,
            plan_source,
            push,
            telemetry,
            clock,
            status,
            control,
        }
    }

    /// An active plan at the base time plus a fresh read per tick.
    fn active_fixture(h: &mut Harness, n_script_reads: usize) {
        h.plan_source
            .script(vec![Ok(Some(plan(base_unix() - 600, 3, "battery1")))]);
        h.device.script(
            (0..n_script_reads)
                .map(|_| Ok(snapshot(50.0, base_unix())))
                .collect(),
        );
    }

    // --- Loop behaviour --------------------------------------------

    #[tokio::test]
    async fn an_active_plan_applies_the_guarded_limits_every_tick() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        active_fixture(&mut h, 2);

        h.control.tick().await;
        h.control.tick().await;

        // apply_limits runs unconditionally, even when the limits
        // are unchanged (restart re-assertion).
        assert_eq!(
            h.device.applied(),
            vec![expected_limits(), expected_limits()]
        );
        assert_eq!(h.device.hands_offs(), 0);
        assert_eq!(h.push.pushes(), 2);

        let status = h.status.snapshot().status;
        assert!(!status.plan_stale);
        assert_eq!(status.last_limits, Some(expected_limits()));
        // The plan was generated 600 s before the base time.
        assert_eq!(status.plan_age_s, Some(600));
        assert_eq!(status.consecutive_poll_failures, 0);
    }

    #[tokio::test]
    async fn a_read_failure_skips_the_whole_tick() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        active_fixture(&mut h, 0);
        h.device
            .script(vec![Err(anyhow::anyhow!("Modbus timeout"))]);

        h.control.tick().await;

        // No push, no guard, no apply, no hands-off: the tick is
        // skipped entirely.
        assert_eq!(h.push.pushes(), 0);
        assert!(h.device.applied().is_empty());
        assert_eq!(h.device.hands_offs(), 0);
        assert_eq!(h.status.snapshot().status.consecutive_poll_failures, 1);
    }

    #[tokio::test]
    async fn the_device_alarm_fires_after_the_configured_age_and_resets_on_success() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        active_fixture(&mut h, 0);
        h.device.script(vec![
            Err(anyhow::anyhow!("Modbus timeout")),
            Err(anyhow::anyhow!("Modbus timeout")),
            Err(anyhow::anyhow!("Modbus timeout")),
            Ok(snapshot(50.0, base_unix())),
        ]);

        // First failure at the base time: the streak is 0 s old.
        h.control.tick().await;
        assert!(!h.status.snapshot().status.device_poll_alarm);

        // 299 s later: still below the alarm age.
        h.clock.advance(299);
        h.control.tick().await;
        assert!(!h.status.snapshot().status.device_poll_alarm);
        assert_eq!(h.status.snapshot().status.consecutive_poll_failures, 2);

        // One more second: the streak is 300 s old; the alarm fires.
        h.clock.advance(1);
        h.control.tick().await;
        assert!(h.status.snapshot().status.device_poll_alarm);
        assert_eq!(h.status.snapshot().status.consecutive_poll_failures, 3);

        // A successful read resets the streak and the alarm.
        h.clock.advance(60);
        h.control.tick().await;
        assert!(!h.status.snapshot().status.device_poll_alarm);
        assert_eq!(h.status.snapshot().status.consecutive_poll_failures, 0);
    }

    #[tokio::test]
    async fn the_alarm_reaches_the_published_status_once_before_the_reset() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        active_fixture(&mut h, 0);
        h.device.script(vec![
            Err(anyhow::anyhow!("Modbus timeout")),
            Err(anyhow::anyhow!("Modbus timeout")),
            Ok(snapshot(50.0, base_unix())),
            Ok(snapshot(50.0, base_unix())),
        ]);

        // First failure at the base time: the streak is 0 s old.
        h.control.tick().await;
        // 300 s later: the alarm fires. The failure tick publishes no
        // telemetry (no snapshot), so nothing reached MQTT yet.
        h.clock.advance(300);
        h.control.tick().await;
        assert!(h.status.snapshot().status.device_poll_alarm);
        assert!(h.telemetry.records().is_empty());

        // The recovery tick publishes the status that still carries
        // the alarm; only after the publish does the reset happen.
        h.control.tick().await;
        let records = h.telemetry.records();
        assert!(
            records
                .last()
                .expect("the recovery tick publishes")
                .1
                .status
                .device_poll_alarm,
            "the first publish after the alarm tick shows device_poll_alarm: true"
        );
        assert!(!h.status.snapshot().status.device_poll_alarm);

        // The next tick publishes the cleared alarm.
        h.control.tick().await;
        let records = h.telemetry.records();
        assert!(
            !records
                .last()
                .expect("the next tick publishes")
                .1
                .status
                .device_poll_alarm
        );
    }

    #[tokio::test]
    async fn a_failed_publish_keeps_the_alarm_for_the_next_tick() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        active_fixture(&mut h, 0);
        h.device.script(vec![
            Err(anyhow::anyhow!("Modbus timeout")),
            Err(anyhow::anyhow!("Modbus timeout")),
            Ok(snapshot(50.0, base_unix())),
            Ok(snapshot(50.0, base_unix())),
        ]);

        h.control.tick().await;
        h.clock.advance(300);
        h.control.tick().await;
        assert!(h.status.snapshot().status.device_poll_alarm);

        // The recovery tick reads well but the publish fails: the
        // alarm stays until one publish carried it.
        h.telemetry.set_failing(true);
        h.control.tick().await;
        assert!(
            h.status.snapshot().status.device_poll_alarm,
            "a failed publish keeps the alarm for the next tick"
        );
        assert!(h.telemetry.records().is_empty());

        // The next publish carries the alarm and clears it after.
        h.telemetry.set_failing(false);
        h.control.tick().await;
        assert!(
            h.telemetry
                .records()
                .last()
                .expect("the publish lands")
                .1
                .status
                .device_poll_alarm
        );
        assert!(!h.status.snapshot().status.device_poll_alarm);
    }

    #[tokio::test]
    async fn a_blocked_broker_does_not_stop_the_control_loop() {
        // The telemetry runs through the publish queue in front of a
        // broker that never answers (design.md section 6): the tick
        // completes although the broker stays blocked.
        struct BlockedBroker;

        #[async_trait]
        impl MqttPublisher for BlockedBroker {
            async fn publish(
                &self,
                _topic: &str,
                _payload: &str,
                _retain: bool,
            ) -> anyhow::Result<()> {
                std::future::pending::<()>().await;
                Ok(())
            }
        }

        let queued = QueuedPublisher::start(Arc::new(BlockedBroker));
        let telemetry = MqttTelemetry::new(
            Identity::new("eos-agent"),
            "homeassistant",
            false,
            vec![],
            queued,
        )
        .expect("the service must build");

        let device = FakeDevice::default();
        let plan_source = FakePlanSource::default();
        let push = FakePush::default();
        let clock = TestClock::new(base_unix());
        let status = Arc::new(StatusShare::new(true));
        let mut control = ControlLoop::new(
            Box::new(device.clone()),
            Box::new(plan_source.clone()),
            Arc::new(push.clone()),
            Some(Arc::new(telemetry) as Arc<dyn TelemetryPublisher>),
            guard_config(),
            "battery1".to_string(),
            settings(300),
            clock,
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
            status,
        );
        plan_source.script(vec![Ok(Some(plan(base_unix() - 600, 3, "battery1")))]);
        device.script(vec![Ok(snapshot(50.0, base_unix()))]);

        tokio::time::timeout(Duration::from_secs(2), control.tick())
            .await
            .expect("the tick must not wait on the blocked broker");
        assert_eq!(device.applied().len(), 1);
    }

    #[tokio::test]
    async fn a_push_failure_is_not_fatal_and_retries_next_tick() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        active_fixture(&mut h, 2);
        h.push.set_failing(true);

        h.control.tick().await;
        // The limits still apply although the push failed.
        assert_eq!(h.device.applied(), vec![expected_limits()]);
        assert_eq!(h.push.pushes(), 0);

        // The next tick pushes again.
        h.push.set_failing(false);
        h.control.tick().await;
        assert_eq!(h.push.pushes(), 1);
        assert_eq!(h.device.applied().len(), 2);
    }

    #[tokio::test]
    async fn the_loop_publishes_the_state_and_status_after_each_successful_tick() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        active_fixture(&mut h, 2);

        h.control.tick().await;
        h.control.tick().await;

        // One publish per successful tick: the snapshot and the
        // status of that tick (design.md sections 4 and 6).
        let records = h.telemetry.records();
        assert_eq!(records.len(), 2);
        for (snapshot, status) in &records {
            assert_eq!(snapshot.soc.soc_pct, 50.0);
            // The harness runs in read-only mode.
            assert!(status.read_only);
            assert!(!status.status.plan_stale);
            assert_eq!(status.status.last_limits, Some(expected_limits()));
        }
    }

    #[tokio::test]
    async fn a_read_failure_publishes_no_telemetry() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        active_fixture(&mut h, 0);
        h.device
            .script(vec![Err(anyhow::anyhow!("Modbus timeout"))]);

        h.control.tick().await;

        // The failed tick is skipped entirely: no telemetry.
        assert!(h.telemetry.records().is_empty());
    }

    #[tokio::test]
    async fn a_telemetry_failure_is_not_fatal_and_the_next_tick_publishes_again() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        active_fixture(&mut h, 2);
        h.telemetry.set_failing(true);

        h.control.tick().await;
        // The loop keeps running although the telemetry failed.
        assert_eq!(h.device.applied(), vec![expected_limits()]);
        assert!(h.telemetry.records().is_empty());

        // The next tick publishes again.
        h.telemetry.set_failing(false);
        h.control.tick().await;
        assert_eq!(h.telemetry.records().len(), 1);
    }

    #[tokio::test]
    async fn without_a_plan_the_loop_releases_and_reports_stale() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        // The plan source reports no plan (404 before the first run).
        h.device.script(vec![Ok(snapshot(50.0, base_unix()))]);

        h.control.tick().await;

        assert_eq!(h.device.hands_offs(), 1);
        assert!(h.device.applied().is_empty());
        // The push still runs: EOS needs fresh data to plan.
        assert_eq!(h.push.pushes(), 1);
        let status = h.status.snapshot().status;
        assert!(status.plan_stale);
        assert_eq!(status.last_limits, None);
        assert_eq!(status.plan_age_s, None);
    }

    #[tokio::test]
    async fn plan_expiry_triggers_hands_off_and_the_stale_state() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        // One slot of 1 h starting 600 s before the base time: the
        // horizon ends exactly at base + 3000 s.
        h.plan_source
            .script(vec![Ok(Some(plan(base_unix() - 600, 1, "battery1")))]);
        h.device.script(vec![
            Ok(snapshot(50.0, base_unix())),
            Ok(snapshot(50.0, base_unix())),
        ]);

        h.control.tick().await;
        assert_eq!(h.device.applied().len(), 1);
        assert_eq!(h.device.hands_offs(), 0);

        // At valid_until the plan is expired (now >= valid_until).
        h.clock.advance(3000);
        h.control.tick().await;

        assert_eq!(h.device.hands_offs(), 1);
        let status = h.status.snapshot().status;
        assert!(status.plan_stale);
        assert_eq!(status.last_limits, None);
    }

    #[tokio::test]
    async fn a_stale_soc_zeroes_the_applied_limits() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        h.plan_source
            .script(vec![Ok(Some(plan(base_unix() - 600, 3, "battery1")))]);
        // The SoC is older than soc_max_age_s: the guard zeroes.
        h.device
            .script(vec![Ok(snapshot(50.0, base_unix() - 1000))]);

        h.control.tick().await;

        assert_eq!(h.device.applied(), vec![ControlLimits::idle()]);
    }

    #[tokio::test]
    async fn a_plan_poll_error_keeps_the_previous_plan() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        active_fixture(&mut h, 0);
        h.device.script(vec![
            Ok(snapshot(50.0, base_unix())),
            Ok(snapshot(50.0, base_unix())),
        ]);
        h.plan_source.script(vec![
            Ok(Some(plan(base_unix() - 600, 3, "battery1"))),
            Err(anyhow::anyhow!("EOS unreachable")),
        ]);

        h.control.tick().await;
        h.clock.advance(60);
        h.control.tick().await;

        // The failed poll kept the first plan: both ticks apply.
        assert_eq!(h.device.applied().len(), 2);
        assert_eq!(h.plan_source.polls(), 2);
    }

    #[tokio::test]
    async fn a_missing_plan_after_one_keeps_the_previous_plan() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        active_fixture(&mut h, 0);
        h.device.script(vec![
            Ok(snapshot(50.0, base_unix())),
            Ok(snapshot(50.0, base_unix())),
        ]);
        h.plan_source.script(vec![
            Ok(Some(plan(base_unix() - 600, 3, "battery1"))),
            // The poll finds no plan (EOS lost its result).
            Ok(None),
        ]);

        h.control.tick().await;
        h.clock.advance(60);
        h.control.tick().await;

        // The empty poll kept the first plan: both ticks apply and
        // the loop does not go stale.
        assert_eq!(h.device.applied().len(), 2);
        assert_eq!(h.device.hands_offs(), 0);
        assert!(!h.status.snapshot().status.plan_stale);
    }

    #[tokio::test]
    async fn a_rejected_plan_keeps_the_previous_plan() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        active_fixture(&mut h, 0);
        h.device.script(vec![
            Ok(snapshot(50.0, base_unix())),
            Ok(snapshot(50.0, base_unix())),
        ]);
        h.plan_source.script(vec![
            Ok(Some(plan(base_unix() - 600, 3, "battery1"))),
            // A plan for another device fails the single-device
            // precondition (design.md section 3.2).
            Ok(Some(plan(base_unix() - 600, 3, "cellar-pack"))),
        ]);

        h.control.tick().await;
        h.clock.advance(60);
        h.control.tick().await;

        assert_eq!(h.device.applied().len(), 2);
        assert_eq!(h.device.applied()[1], expected_limits());
    }

    #[tokio::test]
    async fn the_plan_poll_follows_its_own_cadence() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        h.device.script(vec![
            Ok(snapshot(50.0, base_unix())),
            Ok(snapshot(50.0, base_unix())),
            Ok(snapshot(50.0, base_unix())),
        ]);

        // Tick 1 at the base time: the first poll is due.
        h.control.tick().await;
        assert_eq!(h.plan_source.polls(), 1);

        // 30 s later: the plan poll is not due yet.
        h.clock.advance(30);
        h.control.tick().await;
        assert_eq!(h.plan_source.polls(), 1);

        // At base + 60 s: the second poll is due.
        h.clock.advance(30);
        h.control.tick().await;
        assert_eq!(h.plan_source.polls(), 2);
    }

    #[tokio::test]
    async fn the_stale_state_ends_when_an_active_plan_arrives() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        h.device.script(vec![
            Ok(snapshot(50.0, base_unix())),
            Ok(snapshot(50.0, base_unix())),
        ]);

        // First tick: no plan yet.
        h.control.tick().await;
        assert!(h.status.snapshot().status.plan_stale);

        // The next poll brings an active plan.
        h.plan_source
            .script(vec![Ok(Some(plan(base_unix() - 600, 3, "battery1")))]);
        h.clock.advance(60);
        h.control.tick().await;

        assert!(!h.status.snapshot().status.plan_stale);
        assert_eq!(h.device.applied(), vec![expected_limits()]);
    }

    // --- Run and shutdown ------------------------------------------

    #[tokio::test]
    async fn the_run_loop_ticks_once_per_sleep() {
        let waits: Arc<Mutex<Vec<Duration>>> = Arc::new(Mutex::new(Vec::new()));
        let sleeper = FiniteSleeper::new(2, Arc::clone(&waits));
        let mut h = harness(settings(300), sleeper, Arc::new(NeverShutdown));
        h.device.script(vec![
            Ok(snapshot(50.0, base_unix())),
            Ok(snapshot(50.0, base_unix())),
            Ok(snapshot(50.0, base_unix())),
        ]);

        // Three ticks, two sleeps, then the sleeper ends the run.
        h.control.run().await.expect("the run must end cleanly");
        assert_eq!(h.device.reads(), 3);
        assert_eq!(
            waits.lock().expect("lock").as_slice(),
            [
                Duration::from_secs(60),
                Duration::from_secs(60),
                Duration::from_secs(60)
            ]
        );
    }

    #[tokio::test]
    async fn the_shutdown_signal_releases_the_limits_and_exits() {
        let mut h = harness(
            settings(300),
            Arc::new(PendingSleeper),
            Arc::new(ImmediateShutdown),
        );
        // An active plan: the tick applies the limits, and the
        // shutdown releases them exactly once.
        h.plan_source
            .script(vec![Ok(Some(plan(base_unix() - 600, 3, "battery1")))]);
        h.device.script(vec![Ok(snapshot(50.0, base_unix()))]);

        h.control.run().await.expect("the run must end cleanly");

        assert_eq!(h.device.applied(), vec![expected_limits()]);
        // Shutdown released the limits (design.md section 4).
        assert_eq!(h.device.hands_offs(), 1);
    }

    #[tokio::test]
    async fn a_broken_shutdown_signal_still_releases_the_limits_before_exit() {
        let mut h = harness(
            settings(300),
            Arc::new(PendingSleeper),
            Arc::new(FailingShutdown),
        );
        // An active plan: the tick applies the limits, and the broken
        // shutdown signal still runs the best-effort release.
        active_fixture(&mut h, 1);

        let result = h.control.run().await;
        assert!(
            result.is_err(),
            "the exit stays an error: the signal failure is not swallowed"
        );
        // The design asks for releasing the limits before exit; a
        // broken signal must not leave the limits applied.
        assert_eq!(
            h.device.hands_offs(),
            1,
            "the release runs best effort on the error path"
        );
    }

    #[tokio::test]
    async fn a_failed_release_on_shutdown_does_not_claim_released() {
        let mut h = harness(
            settings(300),
            Arc::new(PendingSleeper),
            Arc::new(ImmediateShutdown),
        );
        // An active plan: the tick applies the limits, and the
        // shutdown release write fails.
        active_fixture(&mut h, 1);
        h.device.set_hands_off_failing(true);

        h.control.run().await.expect("the run must end cleanly");

        assert_eq!(h.device.hands_offs(), 1);
        // The release failed: the published state must not claim
        // "released". The last limits stay in the status, because
        // the device may still hold them.
        let status = h.status.snapshot().status;
        assert_eq!(
            status.last_limits,
            Some(expected_limits()),
            "the status keeps the last limits; it does not claim 'released'"
        );
        assert!(
            !status.plan_stale,
            "the state does not claim a release that did not happen"
        );
    }

    #[tokio::test]
    async fn a_failed_release_on_expiry_does_not_claim_released() {
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        // One slot of 1 h starting 600 s before the base time: the
        // horizon ends exactly at base + 3000 s (as in the expiry
        // test). The first tick applies the limits; then the release
        // write fails and the plan expires.
        h.plan_source
            .script(vec![Ok(Some(plan(base_unix() - 600, 1, "battery1")))]);
        h.device.script(vec![
            Ok(snapshot(50.0, base_unix())),
            Ok(snapshot(50.0, base_unix())),
        ]);

        h.control.tick().await;
        assert_eq!(h.device.applied().len(), 1);

        h.device.set_hands_off_failing(true);
        h.clock.advance(3000);
        h.control.tick().await;

        // The release failed: the published state must not claim
        // "released" — the device may still hold the last limits.
        let status = h.status.snapshot().status;
        assert_eq!(
            status.last_limits,
            Some(expected_limits()),
            "the status keeps the last limits; it does not claim 'released'"
        );
        assert!(
            !status.plan_stale,
            "the state does not claim a release that did not happen"
        );
    }

    #[tokio::test]
    async fn an_error_tick_publishes_the_alarm_status_when_the_alarm_is_raised() {
        // poll_fail_alarm_s = 0: the first failed read raises the
        // alarm right away.
        let mut h = harness(
            settings(0),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        h.device
            .script(vec![Err(anyhow::anyhow!("the device is down"))]);

        h.control.tick().await;

        // The device is down: no tick publish (no snapshot exists),
        // but the status topic carries the alarm on its own.
        assert!(h.telemetry.records().is_empty());
        let statuses = h.telemetry.status_only();
        assert_eq!(statuses.len(), 1);
        assert!(
            statuses[0].status.device_poll_alarm,
            "the alarm status reaches the telemetry on the error tick"
        );
    }

    #[tokio::test]
    async fn an_error_tick_without_an_alarm_change_publishes_nothing() {
        // poll_fail_alarm_s = 300: one failed read raises no alarm.
        let mut h = harness(
            settings(300),
            FiniteSleeper::new(0, Arc::new(Mutex::new(Vec::new()))),
            Arc::new(NeverShutdown),
        );
        h.device
            .script(vec![Err(anyhow::anyhow!("the device is down"))]);

        h.control.tick().await;

        assert!(h.telemetry.records().is_empty());
        assert!(
            h.telemetry.status_only().is_empty(),
            "without an alarm change the error tick stays silent"
        );
    }

    #[tokio::test]
    async fn a_shutdown_state_set_before_the_wait_ends_the_wait_at_once() {
        // The signal state is set before any listener runs: the wait
        // must still end at once (the state, not the listener, ends
        // the wait).
        let state = ShutdownState::new();
        state.received();
        let shutdown = SystemShutdown { state };
        tokio::time::timeout(Duration::from_secs(1), shutdown.wait())
            .await
            .expect("the wait must end at once: the state was set before the wait")
            .expect("the wait must succeed");
    }

    // --- The signal listener seam ------------------------------------

    /// A signal source that ends with a failed registration.
    struct FailingSource;

    #[async_trait]
    impl SignalSource for FailingSource {
        async fn wait(&mut self) -> std::io::Result<()> {
            Err(std::io::Error::other("the registration failed"))
        }
    }

    /// A signal source that ends with a signal.
    struct ReadySource;

    #[async_trait]
    impl SignalSource for ReadySource {
        async fn wait(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    /// A signal source that waits for no signal.
    struct PendingSource;

    #[async_trait]
    impl SignalSource for PendingSource {
        async fn wait(&mut self) -> std::io::Result<()> {
            std::future::pending().await
        }
    }

    fn state_is_set(state: &ShutdownState) -> bool {
        let receiver = state.receiver.try_lock().expect("the test holds the lock");
        let current = receiver.borrow();
        *current
    }

    #[tokio::test]
    async fn both_signal_registrations_failing_ends_the_agent_at_once() {
        // Fail-safe: when both signal registrations fail, no signal
        // can stop the agent. The state marks the shutdown and the
        // agent ends at once, with the limits released before the
        // exit (design.md section 4).
        let state = ShutdownState::new();
        let listener_state = state.clone();
        let task = tokio::spawn(async move {
            run_signal_listener(FailingSource, Some(FailingSource), listener_state).await;
        });
        tokio::time::timeout(Duration::from_secs(1), task)
            .await
            .expect("the listener must end when both registrations fail")
            .expect("the task must join");
        assert!(
            state_is_set(&state),
            "the state must mark the shutdown: an agent that cannot stop does not run"
        );
    }

    #[tokio::test]
    async fn a_signal_from_any_source_marks_the_shutdown() {
        // A signal ends the race and marks the state, also when the
        // other source still waits.
        let state = ShutdownState::new();
        let listener_state = state.clone();
        let task = tokio::spawn(async move {
            run_signal_listener(PendingSource, Some(ReadySource), listener_state).await;
        });
        tokio::time::timeout(Duration::from_secs(1), task)
            .await
            .expect("the listener must end when a signal arrives")
            .expect("the task must join");
        assert!(state_is_set(&state), "the state must mark the shutdown");
    }

    #[tokio::test]
    async fn a_failing_sigterm_registration_still_waits_for_sigint() {
        // The SIGTERM registration fails: the listener keeps waiting
        // for SIGINT only (the log says so).
        let state = ShutdownState::new();
        let listener_state = state.clone();
        let task = tokio::spawn(async move {
            run_signal_listener(ReadySource, None::<FailingSource>, listener_state).await;
        });
        tokio::time::timeout(Duration::from_secs(1), task)
            .await
            .expect("the listener must end when SIGINT arrives")
            .expect("the task must join");
        assert!(state_is_set(&state), "the state must mark the shutdown");
    }

    #[tokio::test]
    async fn a_shutdown_signal_during_the_wait_ends_the_wait() {
        // The signal arrives while the wait runs: the persistent
        // state carries it to the wait.
        let state = ShutdownState::new();
        let shutdown = SystemShutdown {
            state: state.clone(),
        };
        let waiting = tokio::spawn(async move { shutdown.wait().await });
        tokio::time::sleep(Duration::from_millis(10)).await;
        state.received();
        tokio::time::timeout(Duration::from_secs(1), waiting)
            .await
            .expect("the wait must end when the state is set")
            .expect("the task must join")
            .expect("the wait must succeed");
    }
}
