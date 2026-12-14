//! End-to-end tests for the control loop (design.md § Testing).
//!
//! One scenario runs the real [`ControlLoop`] over the fakes:
//!
//! - a fake Modbus device: the device-lib mock interface with the
//!   real Deye device definition, plus a write log;
//! - a stub EOS HTTP server: the plan endpoint (a scriptable answer)
//!   and the measurement endpoint (recorded requests);
//! - a fake MQTT publisher: records the published status;
//! - a controllable clock and a manual sleeper: the test moves time
//!   and releases every wait.
//!
//! The scenario walks the full plan lifecycle: startup without a
//! plan (hands-off, 38 A / 38 A written once), the first plan (guard
//! limits on the registers and the pushed measurement values), the
//! deadband (no new write for unchanged limits), plan expiry
//! (hands-off again, `plan_stale`), a new plan (limits re-asserted),
//! and the shutdown (hands-off, released status).

use std::collections::VecDeque;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Mutex as StdMutex, Mutex};
use std::time::Duration;

use async_trait::async_trait;
use chrono::{TimeZone, Utc};
use std::sync::atomic::{AtomicI64, Ordering};

use device_lib::{DeviceConfig, MockRegisterInterface, ModbusDevice, RegisterInterface};

use crate::config::{EosConfig, InverterConfig, MeterConfig};
use crate::control::soc_managed::SocManagedInverter;
use crate::eos::measurement::EosMeasurementPusher;
use crate::modbus::counter::CounterRegisters;
use crate::plan::eos::EosPlanSource;
use crate::plan::guard::GuardConfig;
use crate::runtime::clock::{Clock, Sleeper};
use crate::runtime::control_loop::{
    ControlLoop, LoopSettings, MeasurementPush, ShutdownSignal, TelemetryPublisher,
};
use crate::runtime::status::{PublishedStatus, StatusShare};
use crate::types::ControlLimits;

/// The real Deye device definition: the fake device serves its
/// sensors and registers.
const DEFINITION: &str = include_str!("../../assets/Sunsynk-3phase-device_definition.toml");

/// 2026-12-12T10:00:00Z, the fixed test epoch.
fn base_unix() -> i64 {
    Utc.with_ymd_and_hms(2026, 12, 12, 10, 0, 0)
        .single()
        .expect("the test epoch must exist")
        .timestamp()
}

/// The device definition sensors, resolved once per fixture.
fn deye_sensors() -> Vec<device_lib::SensorDefinition> {
    let config: DeviceConfig = toml::from_str(DEFINITION).expect("the Deye definition must parse");
    config.resolve().expect("the Deye definition must resolve")
}

/// The inverter config of the test: writes are real (not read-only).
fn inverter_config() -> InverterConfig {
    InverterConfig {
        tty: "/dev/ttyACM0".to_string(),
        device_definition_path: std::path::PathBuf::from(
            "assets/Sunsynk-3phase-device_definition.toml",
        ),
        nominal_voltage_v: 307.2,
        max_register_current_a: 38.0,
        rated_charge_power_w: 11674.0,
        rated_discharge_power_w: 11674.0,
        read_only: false,
        charge_current_sensor: "Battery Max Charge current".to_string(),
        discharge_current_sensor: "Battery Max Discharge current".to_string(),
        modbus_baud: 9600,
        modbus_slave_id: 1,
    }
}

// --- The fake Modbus device ----------------------------------------

/// The fake Modbus bus: the device-lib mock interface plus a log of
/// every write frame, so the test can tell "no write" from "a write
/// of the same value".
#[derive(Default)]
struct FakeBus {
    inner: MockRegisterInterface,
    writes: Mutex<Vec<(u16, Vec<u16>)>>,
}

impl FakeBus {
    fn new() -> Self {
        Self::default()
    }

    /// Writes: the start address and the written register values.
    fn writes(&self) -> Vec<(u16, Vec<u16>)> {
        self.writes.lock().expect("write log lock").clone()
    }

    /// The current value of one register.
    fn register(&self, address: u16) -> Option<u16> {
        self.inner
            .registers
            .try_lock()
            .expect("register lock")
            .get(&address)
            .copied()
    }

    /// Seeds the cumulative counters and the SoC of one reading:
    /// 1000/2000/3000/4000 kWh counters (U32 x 0.1) and 50 % SoC.
    fn seed_reading(&self) {
        let mut registers = self.inner.registers.try_lock().expect("register lock");
        for (address, value) in [(522u16, 10000u32), (524, 20000), (527, 30000), (534, 40000)] {
            // The firmware places the low word at the lower address.
            registers.insert(address, value as u16);
            registers.insert(address + 1, (value >> 16) as u16);
        }
        registers.insert(588, 50); // Battery 1 SOC, percent
    }
}

/// A shareable bus handle: `ModbusDevice` owns its interface box, so
/// the meter device and the control device each hold one share.
#[derive(Clone)]
struct SharedBus(std::sync::Arc<FakeBus>);

#[async_trait]
impl RegisterInterface for SharedBus {
    async fn read_registers(
        &self,
        address: u16,
        count: u16,
    ) -> Result<Vec<u16>, device_lib::Error> {
        self.0.inner.read_registers(address, count).await
    }

    async fn read_input_registers(
        &self,
        address: u16,
        count: u16,
    ) -> Result<Vec<u16>, device_lib::Error> {
        self.0.inner.read_input_registers(address, count).await
    }

    async fn read_coils(&self, address: u16, count: u16) -> Result<Vec<bool>, device_lib::Error> {
        self.0.inner.read_coils(address, count).await
    }

    async fn read_discrete_inputs(
        &self,
        address: u16,
        count: u16,
    ) -> Result<Vec<bool>, device_lib::Error> {
        self.0.inner.read_discrete_inputs(address, count).await
    }

    async fn write_register(&self, address: u16, value: u16) -> Result<(), device_lib::Error> {
        self.0
            .writes
            .lock()
            .expect("write log lock")
            .push((address, vec![value]));
        self.0.inner.write_register(address, value).await
    }

    async fn write_registers(&self, address: u16, values: &[u16]) -> Result<(), device_lib::Error> {
        self.0
            .writes
            .lock()
            .expect("write log lock")
            .push((address, values.to_vec()));
        self.0.inner.write_registers(address, values).await
    }

    async fn write_coil(&self, address: u16, value: bool) -> Result<(), device_lib::Error> {
        self.0.inner.write_coil(address, value).await
    }
}

// --- The stub EOS server -------------------------------------------

/// The recorded request: the request line (method and target).
#[derive(Debug, Clone)]
struct RecordedRequest {
    line: String,
}

/// One scripted answer of the plan endpoint.
#[derive(Clone, Default)]
enum PlanAnswer {
    /// 404: EOS has no plan yet.
    #[default]
    NoPlan,
    /// A solution body with status 200.
    Body(String),
}

/// The plan script: a queue of answers; when the queue is empty the
/// last answer repeats (the stub always has an answer).
#[derive(Default)]
struct PlanRouter {
    queue: VecDeque<PlanAnswer>,
    last: PlanAnswer,
}

impl PlanRouter {
    fn next(&mut self) -> PlanAnswer {
        if let Some(answer) = self.queue.pop_front() {
            self.last = answer.clone();
            answer
        } else {
            self.last.clone()
        }
    }
}

/// The stub EOS HTTP server: a plan endpoint with a scriptable
/// answer and a measurement endpoint, both recording every request.
struct StubEos {
    base_url: String,
    requests: StdMutex<Vec<RecordedRequest>>,
    router: StdMutex<PlanRouter>,
}

impl StubEos {
    /// Starts the stub on a free local port.
    fn start() -> std::sync::Arc<Self> {
        let listener = TcpListener::bind("127.0.0.1:0").expect("the stub must bind");
        let addr = listener
            .local_addr()
            .expect("the stub must report its address");
        let stub = std::sync::Arc::new(Self {
            base_url: format!("http://{addr}"),
            requests: StdMutex::new(Vec::new()),
            router: StdMutex::new(PlanRouter::default()),
        });
        let shared = std::sync::Arc::clone(&stub);
        std::thread::spawn(move || {
            for stream in listener.incoming() {
                let Ok(stream) = stream else {
                    continue;
                };
                let shared = std::sync::Arc::clone(&shared);
                std::thread::spawn(move || shared.serve(stream));
            }
        });
        stub
    }

    /// Queues the answer of the next plan poll.
    fn set_plan(&self, answer: PlanAnswer) {
        self.router
            .lock()
            .expect("router lock")
            .queue
            .push_back(answer);
    }

    /// Every recorded request.
    fn requests(&self) -> Vec<RecordedRequest> {
        self.requests.lock().expect("request lock").clone()
    }

    /// The pushed values of one measurement key, in push order.
    fn measurement_values(&self, key: &str) -> Vec<String> {
        self.requests()
            .into_iter()
            .filter(|request| {
                request.line.starts_with("PUT /v1/measurement/value?")
                    && request.line.contains(&format!("key={key}"))
            })
            .filter_map(|request| {
                // The query sits between the path and the protocol:
                // "PUT /v1/...?datetime=...&key=...&value=... HTTP/1.1".
                let query = request
                    .line
                    .split_once(' ')
                    .and_then(|(_, rest)| rest.split_once('?'))
                    .map(|(_, query)| query.to_string())?;
                // The protocol token follows the query after a space.
                let query = query.split(' ').next().unwrap_or_default().to_string();
                query
                    .split('&')
                    .find(|part| part.starts_with("value="))
                    .map(|part| part["value=".len()..].to_string())
            })
            .collect()
    }

    /// One connection: read the request, record it, answer by route.
    fn serve(&self, mut stream: TcpStream) {
        let Some((line, _body)) = read_request(&mut stream) else {
            return;
        };
        self.requests
            .lock()
            .expect("request lock")
            .push(RecordedRequest { line: line.clone() });

        let target = line.split_whitespace().nth(1).unwrap_or_default();
        let (status, answer) = if target.starts_with("/v1/energy-management/optimization/solution")
        {
            match self.router.lock().expect("router lock").next() {
                PlanAnswer::Body(body) => ("200 OK".to_string(), body),
                PlanAnswer::NoPlan => ("404 Not Found".to_string(), String::new()),
            }
        } else if target.starts_with("/v1/measurement/value") {
            ("200 OK".to_string(), String::new())
        } else {
            ("404 Not Found".to_string(), String::new())
        };
        respond(&mut stream, &status, &answer);
    }
}

/// Reads one HTTP request: the request line plus the body (when a
/// `content-length` header announces one). `None` means the client
/// disconnected before the request was complete.
fn read_request(stream: &mut TcpStream) -> Option<(String, String)> {
    let mut buffer = Vec::new();
    let mut chunk = [0u8; 4096];
    let (head_end, content_length) = {
        let mut length = 0usize;
        let mut head_end = 0usize;
        'headers: loop {
            if let Some(position) = buffer.windows(4).position(|w| w == b"\r\n\r\n") {
                head_end = position + 4;
                let head = String::from_utf8_lossy(&buffer[..head_end]).to_string();
                for line in head.lines() {
                    let Some((name, value)) = line.split_once(':') else {
                        continue;
                    };
                    if !name.eq_ignore_ascii_case("content-length") {
                        continue;
                    }
                    if let Ok(parsed) = value.trim().parse::<usize>() {
                        length = parsed;
                    }
                }
                break 'headers;
            }
            match stream.read(&mut chunk) {
                Ok(0) => break 'headers,
                Ok(count) => buffer.extend_from_slice(&chunk[..count]),
                Err(_) => return None,
            }
        }
        (head_end, length)
    };
    while buffer.len() < head_end + content_length {
        match stream.read(&mut chunk) {
            Ok(0) | Err(_) => break,
            Ok(count) => buffer.extend_from_slice(&chunk[..count]),
        }
    }
    let request = String::from_utf8_lossy(&buffer).to_string();
    request
        .split_once("\r\n\r\n")
        .map(|(head, body)| {
            (
                head.lines().next().unwrap_or_default().to_string(),
                body.to_string(),
            )
        })
        .or_else(|| Some((request, String::new())))
}

/// Answers one request; a disconnected client is not an error (the
/// client may close after the answer).
fn respond(stream: &mut TcpStream, status: &str, body: &str) {
    let head = format!(
        "HTTP/1.1 {status}\r\ncontent-length: {}\r\nconnection: close\r\n\r\n",
        body.len()
    );
    let result = stream
        .write_all(head.as_bytes())
        .and_then(|()| stream.write_all(body.as_bytes()))
        .and_then(|()| stream.flush());
    if let Err(error) = result {
        eprintln!("the stub EOS server: the client disconnected: {error}");
    }
}

// --- The time, sleep and shutdown controls -------------------------

/// A fixed clock the test moves by hand.
struct FakeClock {
    now: AtomicI64,
}

impl FakeClock {
    fn new(start_unix: i64) -> std::sync::Arc<Self> {
        std::sync::Arc::new(Self {
            now: AtomicI64::new(start_unix),
        })
    }

    fn advance(&self, seconds: i64) {
        self.now.fetch_add(seconds, Ordering::SeqCst);
    }
}

impl Clock for FakeClock {
    fn now_unix(&self) -> i64 {
        self.now.load(Ordering::SeqCst)
    }
}

/// The manual sleeper: every sleep records its duration, announces
/// that the current tick is complete (one semaphore permit), and
/// waits for the test to release it. The test controls the pace of
/// the whole loop.
#[derive(Clone)]
struct ManualSleeper {
    state: std::sync::Arc<tokio::sync::Mutex<SleeperState>>,
    tick_done: std::sync::Arc<tokio::sync::Semaphore>,
    release_tx: tokio::sync::mpsc::UnboundedSender<()>,
    release_rx: std::sync::Arc<tokio::sync::Mutex<tokio::sync::mpsc::UnboundedReceiver<()>>>,
    max_sleeps: usize,
}

#[derive(Default)]
struct SleeperState {
    durations: Vec<Duration>,
    count: usize,
}

impl ManualSleeper {
    /// A sleeper that allows `max_sleeps` waits; the wait after that
    /// fails and ends the loop cleanly (the test control).
    fn new(max_sleeps: usize) -> std::sync::Arc<Self> {
        let (release_tx, release_rx) = tokio::sync::mpsc::unbounded_channel();
        std::sync::Arc::new(Self {
            state: std::sync::Arc::new(tokio::sync::Mutex::new(SleeperState::default())),
            tick_done: std::sync::Arc::new(tokio::sync::Semaphore::new(0)),
            release_tx,
            release_rx: std::sync::Arc::new(tokio::sync::Mutex::new(release_rx)),
            max_sleeps,
        })
    }

    /// Waits until the current tick is complete (the loop reached its
    /// first sleep). The permit marks one completed tick; `forget`
    /// consumes it for good (a dropped `Permit` would return it, and
    /// the next wait would then see the old tick again).
    async fn wait_for_tick(&self) {
        self.tick_done
            .acquire()
            .await
            .expect("the semaphore never closes")
            .forget();
    }

    /// Moves the clock and releases the current wait; the loop runs
    /// the next tick.
    async fn advance(&self, clock: &FakeClock, seconds: i64) {
        clock.advance(seconds);
        self.release_tx
            .send(())
            .expect("the sleeper receiver is alive while the loop runs");
    }

    /// Every requested sleep duration, in order.
    async fn durations(&self) -> Vec<Duration> {
        self.state.lock().await.durations.clone()
    }
}

#[async_trait]
impl Sleeper for ManualSleeper {
    async fn sleep(&self, duration: Duration) -> anyhow::Result<()> {
        {
            let mut state = self.state.lock().await;
            state.durations.push(duration);
            state.count += 1;
            if state.count > self.max_sleeps {
                anyhow::bail!("the test stop");
            }
        }
        self.tick_done.add_permits(1);
        match self.release_rx.lock().await.recv().await {
            Some(()) => Ok(()),
            None => anyhow::bail!("the test stop"),
        }
    }
}

/// The manual shutdown signal: `trigger` ends the loop like a
/// SIGTERM.
#[derive(Clone)]
struct ManualShutdown {
    tx: tokio::sync::mpsc::UnboundedSender<()>,
    rx: std::sync::Arc<tokio::sync::Mutex<tokio::sync::mpsc::UnboundedReceiver<()>>>,
}

impl ManualShutdown {
    fn new() -> Self {
        let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
        Self {
            tx,
            rx: std::sync::Arc::new(tokio::sync::Mutex::new(rx)),
        }
    }

    /// Sends the shutdown signal (the SIGTERM equivalent).
    fn trigger(&self) {
        self.tx
            .send(())
            .expect("the shutdown receiver is alive while the loop runs");
    }
}

#[async_trait]
impl ShutdownSignal for ManualShutdown {
    async fn wait(&self) -> anyhow::Result<()> {
        match self.rx.lock().await.recv().await {
            Some(()) => Ok(()),
            // A closed channel means the test dropped its handle
            // without triggering: end with an error instead of
            // hanging.
            None => anyhow::bail!("the shutdown channel closed"),
        }
    }
}

/// The fake MQTT publisher: records every published status.
#[derive(Clone)]
struct FakeTelemetry {
    records: std::sync::Arc<StdMutex<Vec<PublishedStatus>>>,
}

impl FakeTelemetry {
    fn new() -> std::sync::Arc<Self> {
        std::sync::Arc::new(Self {
            records: std::sync::Arc::new(StdMutex::new(Vec::new())),
        })
    }

    fn records(&self) -> Vec<PublishedStatus> {
        self.records.lock().expect("record lock").clone()
    }

    fn last(&self) -> PublishedStatus {
        self.records()
            .into_iter()
            .next_back()
            .expect("the loop must have published at least once")
    }
}

#[async_trait]
impl TelemetryPublisher for FakeTelemetry {
    async fn publish_tick(
        &self,
        _snapshot: &crate::types::MeterSnapshot,
        status: &PublishedStatus,
    ) -> anyhow::Result<()> {
        self.records
            .lock()
            .expect("record lock")
            .push(status.clone());
        Ok(())
    }

    async fn publish_status_only(&self, status: &PublishedStatus) -> anyhow::Result<()> {
        // The error-tick alarm status: it lands in the same record,
        // the test inspects the alarm state.
        self.records
            .lock()
            .expect("record lock")
            .push(status.clone());
        Ok(())
    }
}

// --- The harness ----------------------------------------------------

/// The full control loop over the fakes, with the handles the test
/// uses to drive and to inspect it.
struct Harness {
    clock: std::sync::Arc<FakeClock>,
    sleeper: std::sync::Arc<ManualSleeper>,
    shutdown: ManualShutdown,
    bus: std::sync::Arc<FakeBus>,
    stub: std::sync::Arc<StubEos>,
    telemetry: std::sync::Arc<FakeTelemetry>,
    status: std::sync::Arc<StatusShare>,
    handle: tokio::task::JoinHandle<()>,
}

impl Harness {
    /// Builds the full loop and starts it. The first tick runs as
    /// soon as the test waits for it.
    fn start() -> Self {
        let clock = FakeClock::new(base_unix());
        // The sleeps are generous: the scenario drives the loop tick
        // by tick; the cap only guards against a runaway loop.
        let sleeper = ManualSleeper::new(20);
        let shutdown = ManualShutdown::new();
        let bus = std::sync::Arc::new(FakeBus::new());
        bus.seed_reading();
        let stub = StubEos::start();

        let sensors = deye_sensors();
        let meter_device = ModbusDevice::new(
            Box::new(SharedBus(std::sync::Arc::clone(&bus))),
            sensors.clone(),
        );
        let control_device =
            ModbusDevice::new(Box::new(SharedBus(std::sync::Arc::clone(&bus))), sensors);
        let meter = CounterRegisters::new(meter_device, &MeterConfig::default());
        let device_control =
            SocManagedInverter::new(control_device, Box::new(meter), &inverter_config())
                .expect("the Deye definition must serve the control");

        let push = EosMeasurementPusher::new(&stub.base_url, &EosConfig::default());
        let plan_source = EosPlanSource::new(&stub.base_url);
        let telemetry = FakeTelemetry::new();
        let status = std::sync::Arc::new(StatusShare::new(false));

        let guard_config = GuardConfig {
            soc_min_pct: 15.0,
            soc_max_pct: 95.0,
            soc_hysteresis_pct: 0.5,
            // The reading path stamps the real clock (device-lib has
            // no clock seam); the scenario moves a fake clock hours,
            // so the SoC staleness must not fire here. The staleness
            // behaviour itself has its own unit tests (plan/guard).
            soc_max_age_s: 3_153_600_000,
            rated_charge_power_w: 11674.0,
            rated_discharge_power_w: 11674.0,
            grid_import_limit_w: 12000.0,
            grid_export_limit_w: 16000.0,
        };
        let settings = LoopSettings {
            poll_interval: Duration::from_secs(60),
            plan_poll_interval: Duration::from_secs(60),
            poll_fail_alarm_s: 300,
        };

        let shutdown_handle: std::sync::Arc<dyn ShutdownSignal> =
            std::sync::Arc::new(shutdown.clone());
        let clock_handle: std::sync::Arc<dyn Clock> = clock.clone();
        let sleeper_handle: std::sync::Arc<dyn Sleeper> = sleeper.clone();
        let mut control_loop = ControlLoop::new(
            Box::new(device_control),
            Box::new(plan_source),
            std::sync::Arc::new(push) as std::sync::Arc<dyn MeasurementPush>,
            Some(std::sync::Arc::clone(&telemetry) as std::sync::Arc<dyn TelemetryPublisher>),
            guard_config,
            "battery1".to_string(),
            settings,
            clock_handle,
            sleeper_handle,
            shutdown_handle,
            std::sync::Arc::clone(&status),
        );

        let handle = tokio::spawn(async move {
            if let Err(error) = control_loop.run().await {
                log::error!("the test control loop stopped: {error:#}");
            }
        });

        Self {
            clock,
            sleeper,
            shutdown,
            bus,
            stub,
            telemetry,
            status,
            handle,
        }
    }

    /// Waits for the current tick to complete.
    async fn tick(&self) {
        self.sleeper.wait_for_tick().await;
    }

    /// Moves the clock and lets the loop run the next tick; waits
    /// for it to complete.
    async fn step(&self, seconds: i64) {
        self.sleeper.advance(&self.clock, seconds).await;
        self.tick().await;
    }
}

// --- The plan scripts -----------------------------------------------

/// One OHMRAKEL42 solution: `slots` one-hour slots from `start`,
/// every discharge ceiling at `discharge`, charge open at the rated
/// power.
fn solution(generated_at: &str, start: &str, slots: usize, discharge: f64) -> String {
    serde_json::json!({
        "algorithm": "OHMRAKEL42",
        "id": format!("ohmrakel42@{generated_at}"),
        "generated_at": generated_at,
        "start_datetime": start,
        "interval_seconds": 3600,
        "first_slot_fraction": 1.0,
        "battery_ids": ["battery1"],
        "storage_limits": {
            "battery1": {
                "capacity_wh": 11040.0,
                "initial_soc_percentage": 0.0,
                "min_soc_percentage": 15.0,
                "max_charge_power_w": 11674.0,
                "max_discharge_power_w": 11674.0,
            }
        },
        "controls": {
            "battery1_discharge_limit": vec![discharge; slots],
            "battery1_grid_charge": vec![0.0; slots],
            "battery1_pv_charge": vec![1.0; slots],
            "battery1_export": vec![0.0; slots],
        },
        "warnings": [],
    })
    .to_string()
}

/// The limits of the first plan slot (discharge factor 0.5): the
/// charge at the rated power, the discharge at half of it.
fn first_plan_limits() -> ControlLimits {
    ControlLimits {
        charge_limit_w: 11674.0,
        discharge_limit_w: 5837.0,
        grid_charge_limit_w: None,
    }
}

// --- The scenario ----------------------------------------------------

#[tokio::test]
async fn the_full_plan_lifecycle_runs_over_the_fakes() {
    let harness = Harness::start();

    // --- Startup, no plan yet: hands-off, 38 A / 38 A written once.
    harness.tick().await;
    assert_eq!(
        harness.bus.writes(),
        vec![(108, vec![38, 38])],
        "the startup hands-off writes the unrestricted defaults once"
    );
    // The pushed measurements: every counter and the SoC factor.
    assert_eq!(
        harness.stub.measurement_values("eos-grid-import"),
        vec!["1000.000000".to_string()]
    );
    assert_eq!(
        harness.stub.measurement_values("eos-load"),
        vec!["3000.000000".to_string()]
    );
    assert_eq!(
        harness.stub.measurement_values("battery1-soc-factor"),
        vec!["0.500000".to_string()]
    );
    let first = harness.telemetry.last();
    assert!(first.status.plan_stale, "no plan means plan_stale");
    assert_eq!(first.status.last_limits, None);
    // The loop waited one poll interval after the tick.
    assert_eq!(
        harness.sleeper.durations().await,
        vec![Duration::from_secs(60)]
    );

    // --- The first plan arrives: the guarded limits reach the
    // registers (38 A charge, 19 A discharge) and the pushed values.
    harness.stub.set_plan(PlanAnswer::Body(solution(
        "2026-12-12T09:59:00Z",
        "2026-12-12T10:00:00Z",
        4,
        0.5,
    )));
    harness.step(60).await;
    assert_eq!(
        harness.bus.writes(),
        vec![(108, vec![38, 38]), (108, vec![38, 19])],
        "the guard limits are written to the two control registers"
    );
    assert_eq!(harness.bus.register(108), Some(38));
    assert_eq!(harness.bus.register(109), Some(19));
    let second = harness.telemetry.last();
    assert!(!second.status.plan_stale);
    assert_eq!(
        second.status.last_limits,
        Some(first_plan_limits()),
        "the status carries the applied limits"
    );

    // --- An unchanged plan: the deadband skips the write.
    harness.step(60).await;
    assert_eq!(
        harness.bus.writes().len(),
        2,
        "the deadband skips the unchanged triple"
    );

    // --- The plan expires: hands-off (38 A / 38 A, once) and
    // plan_stale. The plan script repeats the last answer, so the
    // polls keep serving the same (now expired) plan.
    harness.step(3600 * 4).await; // 14:01, past valid_until (14:00).
    let writes = harness.bus.writes();
    assert_eq!(
        writes.last(),
        Some(&(108, vec![38, 38])),
        "the expiry releases the limits"
    );
    assert_eq!(writes.len(), 3, "the hands-off writes exactly once");
    let expired = harness.telemetry.last();
    assert!(expired.status.plan_stale);
    assert_eq!(expired.status.last_limits, None);

    // --- A new plan: the limits are re-asserted (the deadband was
    // rearmed by the hands-off).
    harness.stub.set_plan(PlanAnswer::Body(solution(
        "2026-12-12T13:59:00Z",
        "2026-12-12T14:00:00Z",
        2,
        0.25,
    )));
    harness.step(60).await; // 14:02, inside the new plan.
    let writes = harness.bus.writes();
    assert_eq!(
        writes.last(),
        Some(&(108, vec![38, 9])),
        "the new plan re-asserts the limits (0.25 x 11674 W floors to 9 A)"
    );
    assert_eq!(harness.bus.register(109), Some(9));
    let active = harness.telemetry.last();
    assert!(!active.status.plan_stale);

    // --- The shutdown (the SIGTERM equivalent): hands-off and the
    // released status.
    harness.shutdown.trigger();
    harness.handle.await.expect("the loop task must finish");
    let writes = harness.bus.writes();
    assert_eq!(
        writes.last(),
        Some(&(108, vec![38, 38])),
        "the shutdown releases the limits"
    );
    let final_status = harness.status.snapshot();
    assert!(final_status.status.plan_stale);
    assert_eq!(final_status.status.last_limits, None);
}
