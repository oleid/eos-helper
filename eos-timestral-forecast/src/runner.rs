//! The one-shot forecast run (design.md section 12, ADR 0010).
//!
//! One program run is one forecast pass: a systemd timer starts the
//! program every hour, the run computes one load forecast, pushes it
//! to EOS, and exits. There is no loop and no resident process.
//!
//! 1. **Compute**: one Timestral load forecast. A compute failure
//!    retries within the run, up to [`MAX_COMPUTE_ATTEMPTS`], paced
//!    by the retry interval. After the last failure the run ends
//!    with an error (exit code != 0). A short database outage shall
//!    not cost an hour, but a failing run must end — `TimeoutStartSec`
//!    in the service unit is the second guard against a hung run.
//! 2. **Push**: the computed payload goes to EOS. A **transient**
//!    failure (5xx, network, timeout) repeats the push with the
//!    **same** payload (no recomputation in between), up to
//!    [`MAX_PUSH_ATTEMPTS`]. After the last failure the run ends
//!    with an error. A **permanent** rejection
//!    ([`PushError::Permanent`]: 4xx, and every other status a retry
//!    cannot heal — 1xx, 3xx, unknown codes) gets **no** retry: the
//!    HTTP status and the answer body go into the log, and the run
//!    ends with an error. The next timer run computes a fresh
//!    forecast.
//! 3. **Exit codes**: 0 = success (compute ok, push ok); != 0 = any
//!    failure after the retries are exhausted. The systemd oneshot
//!    unit logs the code.
//!
//! There is no disk cache and no fallback: a failed run simply ends
//! with an error, and the next timer run starts fresh (a deliberate
//! design decision, design.md section 12).
//!
//! Compute, push, and the waits are seams: tests control them with
//! fakes, like the eos-agent control loop.

use std::sync::Arc;
use std::time::Duration;

use anyhow::Context;
use async_trait::async_trait;

use crate::pipeline::LoadForecastPayload;
use crate::push::{ForecastPusher, PushError};

/// The compute attempts of one run. A short database outage shall
/// not cost an hour, but a failing run must end: after the cap the
/// run logs the error and exits with an error code (the systemd
/// timer starts the next run; `TimeoutStartSec` guards a hung run).
pub const MAX_COMPUTE_ATTEMPTS: usize = 3;

/// The push attempts of one run: the same payload retries on
/// transient failures. The cap keeps the worst-case run inside
/// `TimeoutStartSec` (the compute and push waits plus the work time).
pub const MAX_PUSH_ATTEMPTS: usize = 5;

/// The seam for the forecast computation: one run produces one
/// payload. An `Err` retries the compute within the run (up to
/// [`MAX_COMPUTE_ATTEMPTS`]).
#[async_trait]
pub trait ForecastCompute: Send + Sync {
    /// Compute one load forecast payload.
    async fn compute(&self) -> anyhow::Result<LoadForecastPayload>;
}

/// Waits for a duration without busy work.
#[async_trait]
pub trait Sleeper: Send + Sync {
    /// Sleep for `duration`.
    async fn sleep(&self, duration: Duration);
}

/// The production sleeper: `tokio::sleep`.
pub struct SystemSleeper;

#[async_trait]
impl Sleeper for SystemSleeper {
    async fn sleep(&self, duration: Duration) {
        tokio::time::sleep(duration).await;
    }
}

/// One forecast run: the compute and push seams plus the retry pace.
pub struct ForecastRun {
    compute: Arc<dyn ForecastCompute>,
    pusher: Arc<dyn ForecastPusher>,
    sleeper: Arc<dyn Sleeper>,
    retry_interval: Duration,
}

impl ForecastRun {
    /// A run from its seams. The retry interval comes from the
    /// `[forecast]` config (`retry_interval_secs`); it paces the
    /// retry attempts inside the run.
    pub fn new(
        compute: Arc<dyn ForecastCompute>,
        pusher: Arc<dyn ForecastPusher>,
        sleeper: Arc<dyn Sleeper>,
        retry_interval: Duration,
    ) -> Self {
        Self {
            compute,
            pusher,
            sleeper,
            retry_interval,
        }
    }

    /// One run: compute, then push. `Ok(())` means exit code 0; an
    /// `Err` means the exit code is not 0 (a retry cap is exhausted,
    /// or the EOS rejected the payload permanently).
    pub async fn run(&self) -> anyhow::Result<()> {
        let payload = self.compute_with_retry().await?;
        self.push_with_retry(&payload).await
    }

    /// The compute with the retries inside the run (up to
    /// [`MAX_COMPUTE_ATTEMPTS`]).
    async fn compute_with_retry(&self) -> anyhow::Result<LoadForecastPayload> {
        let mut attempt = 0;
        loop {
            attempt += 1;
            match self.compute.compute().await {
                Ok(payload) => return Ok(payload),
                Err(error) => {
                    if attempt >= MAX_COMPUTE_ATTEMPTS {
                        // One log path per site: the run propagates
                        // the error and the top level logs it once
                        // (a log here would double the journal line).
                        return Err(error).context("the forecast compute keeps failing");
                    }
                    log::warn!(
                        "the forecast compute failed (attempt {attempt} of \
                         {MAX_COMPUTE_ATTEMPTS}); it repeats after the retry interval: {error:#}"
                    );
                    self.sleeper.sleep(self.retry_interval).await;
                }
            }
        }
    }

    /// The push with the retries inside the run: a transient failure
    /// (5xx, network, timeout) repeats the push with the **same**
    /// payload, up to [`MAX_PUSH_ATTEMPTS`]; a permanent rejection
    /// ends the run without a retry (the next timer run computes a
    /// fresh forecast).
    async fn push_with_retry(&self, payload: &LoadForecastPayload) -> anyhow::Result<()> {
        let mut attempt = 0;
        loop {
            attempt += 1;
            match self.pusher.push(payload).await {
                Ok(()) => return Ok(()),
                Err(error) => {
                    if let PushError::Permanent { .. } = &error {
                        // The EOS rejects the request; a retry with
                        // the same payload cannot help. The error
                        // carries the status and the capped answer
                        // body; one log path per site: the run
                        // propagates the error and the top level logs
                        // it once. The next timer run pushes a fresh
                        // forecast.
                        return Err(
                            anyhow::Error::new(error).context("the EOS rejected the load forecast")
                        );
                    }
                    // A transient failure (5xx) or a network/timeout
                    // failure: the same payload repeats.
                    if attempt >= MAX_PUSH_ATTEMPTS {
                        // One log path per site: propagate, and the
                        // top level logs the error once.
                        return Err(error).context("the forecast push keeps failing");
                    }
                    log::warn!(
                        "the forecast push failed (attempt {attempt} of \
                         {MAX_PUSH_ATTEMPTS}); the same payload repeats after the \
                         retry interval: {error:#}"
                    );
                    self.sleeper.sleep(self.retry_interval).await;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;

    fn payload(value: f64) -> LoadForecastPayload {
        LoadForecastPayload {
            start_datetime: "2024-12-10 11:00:00".to_string(),
            interval: "1 hour".to_string(),
            loadforecast_power_w: vec![value; 72],
        }
    }

    /// One scripted step: a success value, a compute failure text, a
    /// transient push failure (with the 5xx status), or a permanent
    /// (4xx) push rejection text.
    #[derive(Clone)]
    enum Step {
        Ok(f64),
        /// A compute failure: the text goes into the anyhow error.
        Err(String),
        /// A transient push failure (5xx status or network): the run
        /// repeats the same payload.
        Transient(u16),
        /// A permanent push rejection: the run must not repeat the
        /// same payload (design.md section 12).
        Permanent(String),
    }

    /// A compute seam that follows a scripted sequence of steps and
    /// counts every call. After the script every compute fails: the
    /// cap tests must not sneak past the last scripted attempt.
    struct ScriptedCompute {
        steps: Mutex<Vec<Step>>,
        calls: Mutex<usize>,
    }

    impl ScriptedCompute {
        fn new(steps: Vec<Step>) -> Self {
            Self {
                steps: Mutex::new(steps),
                calls: Mutex::new(0),
            }
        }
        fn calls(&self) -> usize {
            *self.calls.lock().expect("the mutex must not be poisoned")
        }
    }

    #[async_trait]
    impl ForecastCompute for ScriptedCompute {
        async fn compute(&self) -> anyhow::Result<LoadForecastPayload> {
            let mut calls = self.calls.lock().expect("the mutex must not be poisoned");
            *calls += 1;
            let index = (*calls).saturating_sub(1);
            let steps = self.steps.lock().expect("the mutex must not be poisoned");
            match steps.get(index) {
                Some(Step::Ok(value)) => Ok(payload(*value)),
                Some(Step::Err(text)) => Err(anyhow::anyhow!("{text}")),
                Some(Step::Transient(_) | Step::Permanent(_)) => {
                    unreachable!("a transient or permanent step belongs to the push script")
                }
                None => Err(anyhow::anyhow!("the compute script is exhausted")),
            }
        }
    }

    /// A push seam that follows a scripted sequence of steps and
    /// records every payload it receives. After the script every
    /// push succeeds.
    struct ScriptedPush {
        steps: Mutex<Vec<Step>>,
        pushed: Mutex<Vec<LoadForecastPayload>>,
    }

    impl ScriptedPush {
        fn new(steps: Vec<Step>) -> Self {
            Self {
                steps: Mutex::new(steps),
                pushed: Mutex::new(Vec::new()),
            }
        }
        fn pushed(&self) -> Vec<LoadForecastPayload> {
            self.pushed
                .lock()
                .expect("the mutex must not be poisoned")
                .clone()
        }
    }

    #[async_trait]
    impl ForecastPusher for ScriptedPush {
        async fn push(&self, payload: &LoadForecastPayload) -> Result<(), PushError> {
            self.pushed
                .lock()
                .expect("the mutex must not be poisoned")
                .push(payload.clone());
            // Pop from the front: the first scripted step is the
            // first push result; after the script every push
            // succeeds.
            let mut steps = self.steps.lock().expect("the mutex must not be poisoned");
            match steps.first() {
                None => Ok(()),
                Some(Step::Ok(_)) => {
                    steps.remove(0);
                    Ok(())
                }
                Some(Step::Transient(_)) => match steps.remove(0) {
                    Step::Transient(status) => Err(PushError::Transient { status }),
                    _ => unreachable!("the script step must be a Transient"),
                },
                Some(Step::Permanent(_)) => match steps.remove(0) {
                    Step::Permanent(text) => Err(PushError::Permanent {
                        status: 401,
                        body: text,
                    }),
                    _ => unreachable!("the script step must be a Permanent"),
                },
                Some(Step::Err(_)) => {
                    unreachable!("a compute failure step belongs to the compute script")
                }
            }
        }
    }

    /// A sleeper that records every requested duration and returns at
    /// once: a test never waits for real time.
    struct RecordingSleeper {
        waits: Arc<Mutex<Vec<Duration>>>,
    }

    impl RecordingSleeper {
        fn new() -> Self {
            Self {
                waits: Arc::new(Mutex::new(Vec::new())),
            }
        }
        /// The recorded waits as a handle the test can inspect after
        /// the run (the run only holds the trait object).
        fn waits(&self) -> Arc<Mutex<Vec<Duration>>> {
            Arc::clone(&self.waits)
        }
    }

    #[async_trait]
    impl Sleeper for RecordingSleeper {
        async fn sleep(&self, duration: Duration) {
            self.waits
                .lock()
                .expect("the mutex must not be poisoned")
                .push(duration);
        }
    }

    /// The recorded waits of a fake sleeper as a plain list.
    fn wait_list(handle: &Arc<Mutex<Vec<Duration>>>) -> Vec<Duration> {
        handle
            .lock()
            .expect("the mutex must not be poisoned")
            .clone()
    }

    /// The retry interval of the tests (the config default).
    fn retry() -> Duration {
        Duration::from_secs(60)
    }

    fn run_of<C, P>(compute: Arc<C>, pusher: Arc<P>, sleeper: Arc<RecordingSleeper>) -> ForecastRun
    where
        C: ForecastCompute + 'static,
        P: ForecastPusher + 'static,
    {
        ForecastRun::new(compute, pusher, sleeper, retry())
    }

    #[tokio::test]
    async fn a_successful_run_computes_and_pushes_once() {
        let compute = Arc::new(ScriptedCompute::new(vec![Step::Ok(1.0)]));
        let pusher = Arc::new(ScriptedPush::new(vec![Step::Ok(0.0)]));
        let sleeper = Arc::new(RecordingSleeper::new());
        let run = run_of(
            Arc::clone(&compute),
            Arc::clone(&pusher),
            Arc::clone(&sleeper),
        );

        run.run().await.expect("a success ends with exit code 0");

        assert_eq!(compute.calls(), 1, "one run computes exactly once");
        assert_eq!(pusher.pushed().len(), 1, "one run pushes exactly once");
        assert!(
            wait_list(&sleeper.waits()).is_empty(),
            "a success waits no retry interval"
        );
    }

    #[tokio::test]
    async fn a_compute_failure_retries_within_the_run() {
        // The first two computes fail, the third succeeds: the run
        // retries inside itself and still ends with exit code 0.
        let compute = Arc::new(ScriptedCompute::new(vec![
            Step::Err("database down".to_string()),
            Step::Err("database down".to_string()),
            Step::Ok(2.0),
        ]));
        let pusher = Arc::new(ScriptedPush::new(vec![Step::Ok(0.0)]));
        let sleeper = Arc::new(RecordingSleeper::new());
        let run = run_of(
            Arc::clone(&compute),
            Arc::clone(&pusher),
            Arc::clone(&sleeper),
        );

        run.run().await.expect("the retry succeeds: exit code 0");

        assert_eq!(compute.calls(), 3, "the compute retries within the run");
        assert_eq!(pusher.pushed(), vec![payload(2.0)]);
        assert_eq!(
            wait_list(&sleeper.waits()),
            vec![retry(), retry()],
            "two waits stand between the three attempts"
        );
    }

    #[tokio::test]
    async fn a_compute_that_fails_three_times_ends_with_an_error() {
        // The cap: three failed computes end the run with an error;
        // no push goes out.
        let compute = Arc::new(ScriptedCompute::new(vec![
            Step::Err("database down".to_string()),
            Step::Err("database down".to_string()),
            Step::Err("database down".to_string()),
        ]));
        let pusher = Arc::new(ScriptedPush::new(vec![]));
        let sleeper = Arc::new(RecordingSleeper::new());
        let run = run_of(
            Arc::clone(&compute),
            Arc::clone(&pusher),
            Arc::clone(&sleeper),
        );

        let result = run.run().await;
        assert!(result.is_err(), "the exhausted run ends with an error");
        assert_eq!(compute.calls(), 3, "the cap stops the compute retries");
        assert!(pusher.pushed().is_empty(), "a failed compute never pushes");
        assert_eq!(wait_list(&sleeper.waits()), vec![retry(), retry()]);
    }

    #[tokio::test]
    async fn a_transient_push_failure_retries_the_same_payload() {
        // The compute succeeds once; the first two pushes fail. The
        // push retries must use the same payload and must not
        // trigger a new compute.
        let compute = Arc::new(ScriptedCompute::new(vec![Step::Ok(3.0)]));
        let pusher = Arc::new(ScriptedPush::new(vec![
            Step::Transient(503),
            Step::Transient(503),
            Step::Ok(0.0),
        ]));
        let sleeper = Arc::new(RecordingSleeper::new());
        let run = run_of(
            Arc::clone(&compute),
            Arc::clone(&pusher),
            Arc::clone(&sleeper),
        );

        run.run().await.expect("the retry succeeds: exit code 0");

        assert_eq!(compute.calls(), 1, "a push retry never recomputes");
        let pushed = pusher.pushed();
        assert_eq!(pushed.len(), 3, "two failures plus the success");
        assert!(
            pushed.iter().all(|sent| *sent == payload(3.0)),
            "the push retries must carry the same payload"
        );
        assert_eq!(wait_list(&sleeper.waits()), vec![retry(), retry()]);
    }

    #[tokio::test]
    async fn a_push_that_succeeds_on_the_last_attempt_still_succeeds() {
        // The cap boundary: four failures, then the fifth attempt
        // (the last allowed one) succeeds — exit code 0.
        let compute = Arc::new(ScriptedCompute::new(vec![Step::Ok(4.0)]));
        let pusher = Arc::new(ScriptedPush::new(vec![
            Step::Transient(503),
            Step::Transient(503),
            Step::Transient(503),
            Step::Transient(503),
            Step::Ok(0.0),
        ]));
        let sleeper = Arc::new(RecordingSleeper::new());
        let run = run_of(
            Arc::clone(&compute),
            Arc::clone(&pusher),
            Arc::clone(&sleeper),
        );

        run.run()
            .await
            .expect("the last attempt succeeds: exit code 0");

        let pushed = pusher.pushed();
        assert_eq!(pushed.len(), 5, "five attempts: the cap is reachable");
        assert!(pushed.iter().all(|sent| *sent == payload(4.0)));
        assert_eq!(
            wait_list(&sleeper.waits()),
            vec![retry(), retry(), retry(), retry()]
        );
    }

    #[tokio::test]
    async fn a_push_that_fails_five_times_ends_with_an_error() {
        // The cap: five failed pushes end the run with an error; no
        // sixth attempt goes out.
        let compute = Arc::new(ScriptedCompute::new(vec![Step::Ok(5.0)]));
        let pusher = Arc::new(ScriptedPush::new(vec![
            Step::Transient(503),
            Step::Transient(503),
            Step::Transient(503),
            Step::Transient(503),
            Step::Transient(503),
        ]));
        let sleeper = Arc::new(RecordingSleeper::new());
        let run = run_of(
            Arc::clone(&compute),
            Arc::clone(&pusher),
            Arc::clone(&sleeper),
        );

        let result = run.run().await;
        assert!(result.is_err(), "the exhausted run ends with an error");
        let pushed = pusher.pushed();
        assert_eq!(pushed.len(), 5, "the cap stops the push retries");
        assert!(
            pushed.iter().all(|sent| *sent == payload(5.0)),
            "every attempt carries the same payload"
        );
        assert_eq!(
            wait_list(&sleeper.waits()),
            vec![retry(), retry(), retry(), retry()],
            "four waits stand between the five attempts"
        );
    }

    #[tokio::test]
    async fn a_permanent_push_rejection_ends_the_run_without_a_retry() {
        // The EOS rejects the push permanently (4xx): no retry
        // carries the rejected payload again, and the run ends with
        // an error. The next timer run computes a fresh forecast
        // (design.md section 12).
        let compute = Arc::new(ScriptedCompute::new(vec![Step::Ok(1.0)]));
        let pusher = Arc::new(ScriptedPush::new(vec![Step::Permanent(
            "invalid token".to_string(),
        )]));
        let sleeper = Arc::new(RecordingSleeper::new());
        let run = run_of(
            Arc::clone(&compute),
            Arc::clone(&pusher),
            Arc::clone(&sleeper),
        );

        let result = run.run().await;
        let error = result.expect_err("the rejection ends the run with an error");
        assert_eq!(
            pusher.pushed().len(),
            1,
            "a permanent rejection gets no retry"
        );
        assert!(
            wait_list(&sleeper.waits()).is_empty(),
            "a permanent rejection waits no retry interval"
        );
        // The propagated error carries the status and the answer
        // body: the top level logs them once.
        let text = format!("{error:#}");
        assert!(text.contains("401"), "the error names the status: {text}");
        assert!(
            text.contains("invalid token"),
            "the error names the answer body: {text}"
        );
    }
}
