# eos-agent — interface & runtime design

## 1. Goal

`eos-agent` is the runtime on a Linux host that connects a household
battery inverter (currently: Deye/Sunsynk 3-phase HV, BYD HVM battery) to
the [Akkudoktor EOS](https://github.com/Akkudoktor-EOS/EOS) planner
running on the same host (REST, port 8503). It:

1. polls the inverter over Modbus (serial RTU, e.g. `/dev/ttyACM0`),
2. pushes **meter counters** and **SoC** to EOS every poll tick,
3. fetches the OHMRAKEL42 **plan** by polling every 60 s,
4. applies the plan to the inverter as **limits** (permissions, not
   commands),
5. publishes telemetry to MQTT with Home Assistant discovery.

## 2. Architecture

```mermaid
flowchart LR
    subgraph Agent [eos-agent process on Linux host]
        POLL[Modbus poller<br/>polling_interval]
        SNAP[Meter snapshot]
        EOSC[EOS REST client<br/>measurements + SoC]
        PLAN[PlanSource<br/>poll 60 s, normalize]
        GUARD[guard: pure fn<br/>slot + snapshot to Limits]
        DC[DeviceControl<br/>W-to-A, clamp, deadband]
        MQTT[MQTT telemetry<br/>HA discovery]
    end
    WR[Deye inverter<br/>Modbus RTU] --> POLL --> SNAP
    SNAP --> EOSC
    SNAP --> GUARD
    PLAN --> GUARD
    GUARD --> DC --> WR
    SNAP --> MQTT
    EOSC <-->|REST :8503| EOS[EOS server<br/>ems interval 300 s]
    EOS -->|plan JSON| PLAN
```

The workspace has three members: `device-lib` (vendored Modbus layer),
`eos-agent` (the agent binary), and `eos-timestral-forecast` (the
load forecast binary; see §11). The agent modules are `modbus/`,
`eos/`, `plan/`, `control/`, `runtime/`, `telemetry/`, `types.rs`, and
`config.rs`. The end-to-end test is in `tests/e2e/mod.rs` and is included
by `src/main.rs` in test builds.

## 3. Interfaces

Signatures are the contract; names may tighten during implementation,
semantics may not change without a new decision.

### 3.1 `DeviceControl` (`control/`)

Maps Modbus data to Rust types and applies scaling. It contains no planning or policy logic.

```rust
#[async_trait]
pub trait DeviceControl {
    /// One Modbus read cycle: counters, instantaneous watts, SoC.
    async fn read_snapshot(&mut self) -> Result<MeterSnapshot>;

    /// Idempotent reconciliation of the permission limits.
    /// Implementations: W -> amps (nominal voltage, conservative floor),
    /// hard clamp to max_register_current_a regardless of input,
    /// deadband (skip write when the triple is unchanged),
    /// read_only mode (log instead of write).
    async fn apply_limits(&mut self, limits: ControlLimits) -> Result<()>;

    /// Reset limits to unrestricted defaults and write nothing further
    /// until the next `apply_limits`. Used when the plan expires.
    async fn hands_off(&mut self) -> Result<()>;
}

/// Permission limits in watts.
pub struct ControlLimits {
    pub charge_limit_w: f64,
    pub discharge_limit_w: f64,
    /// Grid-charge ceiling in watts; `None` (and `Some(0.0)`) means
    /// "no grid charging". Phase 1: always `None`, never written to a
    /// register (grid charging needs further inverter-side
    /// configuration; see §9). The field exists for interface
    /// stability: EOS plans grid charge as a fine-grained factor
    /// (10 %-`charge_rates`, optionally finer via `charge_power_step_w`),
    /// so a bool would discard the plan's granularity — a watt ceiling
    /// is the lossless intermediate language from which the amps for
    /// the grid-charge-current register can later be derived.
    pub grid_charge_limit_w: Option<f64>,
}
```

Phase 1 writes exactly two holding registers (Deye definition):
`Battery Max Charge current` (108) and `Battery Max Discharge current`
(109), as amps, floored conservatively (never round up), clamped to
`max_register_current_a` (38 A) **from eos-agent config** (config is the
source of truth; the device definition carries no current range).
When grid charging is ever wired up, the same W→A pipeline additionally
feeds `Grid Charge Battery current` (128) plus the boolean enable
`Grid Charge enabled` (130).

**Deadband**: a write is skipped when the triple
(`charge_limit_w`, `discharge_limit_w`, `grid_charge_limit_w`) is
unchanged from the last written triple. In Phase 1 the grid-charge
component is constantly `None` and registers 128/130 are never touched.
A write failure invalidates the deadband state: Modbus has no
read-back, and the ACK can be lost although the device took the
write. After a write failure the state is empty, and the next
`apply_limits` (or `hands_off`) writes again — the agent never claims
a triple that the device did not confirm.

### 3.2 Guard layer (`plan/` guardrails)

```rust
/// Turns the active slot plus a fresh SoC sample into limits.
/// Deterministic, no IO, no clock reads (the time comes in via an
/// argument), fully unit-testable without hardware. The
/// implementation is a stateful wrapper (`guard.rs`): the hysteresis
/// latch and the clamp-warning dedup keep state, so the call takes
/// `&mut self`. Warnings travel in the output, the guard never logs.
pub struct Guard { /* hysteresis latch, remembered clamp warnings */ }

impl Guard {
    pub fn limits(
        &mut self,
        slot: &ActiveSlot,          // resolved slot incl. remaining fraction
        soc: &SoCSample,            // SoC freshness matters here
        now: DateTime<FixedOffset>, // injected clock, no IO
        config: &GuardConfig,       // soc floor/ceiling + hysteresis,
                                    // grid import/export limits, policy
    ) -> GuardOutput;               // ControlLimits + warnings
}
```

Responsibilities (and *only* these):

- **SoC gating** (software-side; the inverter has no SoC-limit register):
  charge ceiling with hysteresis latch near `soc_max`, hard floor at
  `soc_min` when discharging.
- **Clamping** to configured grid import/export and rated power; the
  charge ceiling carries the plan's `max_charge_w` as a second cap
  (charge cap = `min(rated charge power, plan max_charge_w)`): when
  EOS lowers the charge power (e.g. BMS derating), the agent follows.
- **Policy**: `grid_charge_limit_w` is always `None` in Phase 1; a plan
  slot with `grid_charge > 0` or `export > 0` produces a warning, not an
  action. (When grid charging is enabled, the guard must honour EOS's
  FORCED_CHARGE invariants: `grid_charge > 0` implies no discharge and
  no export, PV charging stays permitted.)
- SoC stale (older than `soc_max_age_s`, default 300 s) **or invalid**
  (outside 0–100 %, garbage register reading) → concrete conservative
  limits: **both ceilings 0** (battery idle, inverter stays autonomous
  for the household) plus warning. Exact and unit-testable; resumes
  normal guarding as soon as a valid fresh SoC arrives. Clamp warnings
  are deduplicated (logged once per changed value, not per tick).
- **SoC bounds are technical**: `soc_min` and `soc_max` are hard
  limits. The guard does not apply plan SoC fields because EOS provides
  no per-slot SoC limits.

### Constraints and conventions

- **Single storage device (Phase 1)**: the plan must contain exactly one
  device matching the configured `device_id`; any other plan (more
  devices, unknown ids) is rejected with a warning and the previous
  plan state is kept.
- **Time**: all comparisons (slot resolution, expiry, freshness) happen
  in UTC; local time zone is display-only. DST transitions cannot shift
  slot boundaries because EOS slot times arrive offset-aware and are
  normalised to UTC at parse time.
- **Use live SoC**: `initial_soc_pct` records the value EOS had when it
  planned, which may be 0 % with a `battery_soc_missing` warning. The
  guard uses only the SoC from the latest **Meter snapshot**.

### 3.3 Plan sources (`plan/`)

```rust
#[async_trait]
pub trait PlanSource {
    /// Current plan, or None if no plan exists yet (404 before first
    /// run). Implementations must not block longer than a few seconds.
    async fn current_plan(&mut self) -> Result<Option<Plan>>;
}

/// Normalized, plan-source-independent plan. The EOS adapter is the only
/// implementation in Phase 1; normalization happens exactly once, so
/// first-slot handling, expiry and guardrail inputs are source-agnostic.
pub struct Plan {
    pub source: PlanId,               // e.g. "ohmrakel42@<id>"
    pub generated_at: DateTime<FixedOffset>,
    pub start: DateTime<FixedOffset>, // start of slot 0
    pub interval: TimeDelta,          // 900 s or 3600 s
    pub first_slot_fraction: f64,     // 0..1, share of slot 0 still ahead
    pub valid_until: DateTime<FixedOffset>, // end of control horizon
    pub warnings: Vec<PlanWarning>,
    pub devices: Vec<StorageDevicePlan>,
}

pub struct StorageDevicePlan {
    pub device_id: String,            // "battery1"
    pub capacity_wh: f64,
    pub initial_soc_pct: f64,
    pub min_soc_pct: f64,
    pub max_charge_w: f64,            // from storage_limits
    pub max_discharge_w: f64,
    pub slots: Vec<DeviceSlot>,
}

pub struct DeviceSlot {
    pub start: DateTime<FixedOffset>,
    pub discharge_ceiling: f64,       // 0..1 factor of max_discharge_w
    pub grid_charge: f64,             // 0..1; Phase 1: warn-only
    pub pv_charge: bool,              // 0/1
    pub export: f64,                  // 0..1; Phase 1: warn-only
}
```

**EosPlanSource**: polls
`GET /v1/energy-management/optimization/solution/OHMRAKEL42` every
`plan_poll_interval_s` (default 60). Mapping from `Ohmrakel42Solution`:

- `controls["<id>_discharge_limit"]` → `discharge_ceiling` (factor ×
  `storage_limits[id].max_discharge_power_w` happens in the guard layer,
  keeping raw factors and watts separate until the last moment),
- `_grid_charge`, `_pv_charge`, `_export` → respective fields,
- `storage_limits` → device limits; a negative (or NaN)
  `max_charge_power_w`/`max_discharge_power_w` rejects the plan — the
  agent does not clamp, and the previous plan stays (as on any parse
  error),
- `interval_seconds` + `start_datetime` + `first_slot_fraction` →
  slot grid; `valid_until = start + n_slots × interval`.

No `notify_url` endpoint, no `POST /v1/energy-management/run` trigger —
polling only (EOS re-plans every 300 s on its own).

### 3.4 Meter sources (`modbus/`)

```rust
#[async_trait]
pub trait MeterSource {
    /// One reading cycle: counters, SoC, instantaneous watts, and the
    /// complete raw sensor set, as one snapshot.
    async fn read_snapshot(&mut self) -> Result<MeterSnapshot>;
}

pub struct MeterSnapshot {
    pub counters: MeterCounters,    // grid_import_kwh, grid_export_kwh,
                                    // load_kwh, pv_production_kwh
    pub soc: SoCSample,
    pub pv_w: Option<f64>,          // signed instantaneous watts
    pub load_w: Option<f64>,
    pub grid_w: Option<f64>,
    pub battery_w: Option<f64>,
    pub taken_at: DateTime<FixedOffset>,
    pub sensors: RawSensors,        // the complete raw sensor set
}
```

**CounterRegisters** (Phase 1 implementation, Deye): reads the inverter's
own cumulative registers — `Total Grid Import` (522), `Total Grid
Export` (524), `Total Load Energy` (527), `Total PV Energy` (534), all
U32 × 0.1 kWh — plus `Battery 1 SOC`. The agent does not integrate
power into energy. Inverter counters remain valid across restarts.
A `PowerIntegrator` implementation for inverters without counter
registers is a later option, not built now.

**`MeterSnapshot` contents**: counters, SoC, signed instantaneous watts
(PV, load, grid, battery) — and the **complete raw sensor set** of the
device definition (flattened into the snapshot). The raw set is
mandatory: MQTT publishes every raw sensor as a Home Assistant
entity, so the snapshot must carry the complete set.

### 3.5 EOS push (measurements, SoC)

Per poll tick (`polling_interval_s`, default 60), via
`PUT /v1/measurement/value?datetime=<ts>&key=<key>&value=<v>` —
`datetime` is **required** by the endpoint and is the snapshot's
measurement timestamp in UTC (offset-aware ISO-8601), not the push time:

| Data | Key(s) |
| --- | --- |
| grid import counter | `eos-grid-import` |
| grid export counter | `eos-grid-export` |
| load counter | `eos-load` |
| PV production counter | `eos-pv-production` |
| SoC (0.0–1.0) | `<device_id>-soc-factor` (e.g. `battery1-soc-factor`) |

Keys must match the EOS device config (`grid_import_emr_keys` etc.).
Push SoC every tick to keep it within EOS's 300 s
`measurement_max_age_seconds`. If a reading is outside 0–100 % or is
NaN, skip it and log a warning. EOS then treats the value as stale
instead of receiving an invalid factor.

**Forecasts**: eos-agent pushes no forecasts. EOS fetches its PV
forecast (`PVForecastPVNode`), and `eos-timestral-forecast` supplies
the household load forecast (§11). Prices stay static in EOS config
(buy 0.4094, feed-in 0.07).

EOS re-plans every 300 s using whatever was pushed last; the agent does
not trigger runs.

### 3.6 `device-lib` (vendored Modbus layer)

The vendored layer is implemented and tested. Behaviours the agent
relies on:

- **Timeout resync, both adapters**: a request timeout closes the old
  Modbus context first and opens a fresh connection after. The RTU and
  TCP adapters do the same close-then-reconnect (the TCP parity came
  with the stated-reason fix of commit 69ccbef).
- **Atomic read-modify-write**: the device write lock makes the whole
  RMW sequence (read, bit merge, write) atomic for bitmask registers.
- **Definition validation**: `resolve()` rejects duplicate sensor
  names and sensor addresses above 65535.
- **Scale −1.0 round trip**: the raw value is the negated value,
  wrapped in the data type (the most negative value wraps to itself);
  encode and parse round trip for every signed type.
- **Write frame cap**: an FC 0x10 frame holds at most 123 registers.
  A longer contiguous block splits into several frames, each at most
  123 registers, in address order.
- **ModbusException is not retried**: an exception response is a
  device answer; a retry cannot heal it.
- **Mock**: the mock interface keeps separate memory spaces (holding
  registers, input registers, coils, discrete inputs), like the real
  device (§ Testing).

The shipped Deye device definition (`assets/Sunsynk-3phase-device_definition.toml`)
carries 111 sensors.

## 4. Control loop

```text
every polling_interval_s:
  1. snapshot = device_control.read_snapshot()
  2. eos.push_counters_and_soc(snapshot)          // every tick
  3. mqtt.publish(snapshot)

every plan_poll_interval_s (60):
  4. plan = plan_source.current_plan()
     - None / fetch error: keep current ActivePlan state, log
     - Some: normalize, store as ActivePlan

every polling_interval_s (after 1):
  5. match ActivePlan:
     Some(slot) if slot.start <= now < valid_until:
        output = guard.limits(&slot, &snapshot.soc, now, guard_config)
        device_control.apply_limits(output.limits) // idempotent, deadband
     None or expired (now >= valid_until):
        device_control.hands_off()                // reset to unrestricted
        alarm plan_stale (log + MQTT sensor)      // once per transition
```

### Testing

- **Guard**: pure function ⇒ table-driven unit tests for every branch
  (SoC ceiling/floor with hysteresis, stale-SoC zeroing, clamps,
  warn-only controls, single-device constraint).
- **Control loop**: fake `DeviceControl` records every
  `apply_limits`/`hands_off` call; fake `PlanSource` replays recorded
  `Ohmrakel42Solution` fixtures (incl. expiry, 404-before-first-run,
  `battery_soc_missing`).
- **Meter push / plan parse**: EOS client tested against a stub server;
  the live Linux host plan is the reference fixture.
### Manual read-only validation

This is an operational check, not an automated test. Before enabling
writes, run the loop against the inverter with `read_only = true` and
check the logs.

### Expiry semantics

When the plan expires because EOS is down or no new run arrives, the
agent calls `hands_off`, writes the configured unrestricted limit
(default 38 A) to both registers, and raises `plan_stale`. It writes only
on transition. The status reports a release only after the write
succeeds; on failure, it keeps the last limits and logs the error.

### Error behaviour

- EOS unreachable: plan fetch fails → expiry machinery above; counter
  pushes fail → log + retry next tick (counters are re-read fresh, no
  queue).
- Modbus read failure: skip the tick, keep last-known limits (device
  autonomous within them), alarm after `poll_fail_alarm_s`. The alarm
  stays in the published status until one publish carried it: the
  first publish after the alarm tick shows `device_poll_alarm: true`,
  the next one shows `false`. With the MQTT publish queue in front of
  the broker, the alarm status is a **critical message**: a newer
  (calm) status does not replace it before the broker took it, and a
  failed delivery puts it back into the queue — so the alarm always
  reaches MQTT before the reset can hide it (section 6). While the
  device is down the loop publishes no tick telemetry (no fresh
  snapshot exists); on the error tick where the alarm state changes
  (raised), the **status topic goes out on its own** (with
  `device_poll_alarm: true`), so the alarm reaches MQTT before the
  device recovers. The state topic keeps the last successful
  snapshot.
- The agent never writes anything not derived from `guard()` output;
  `apply_limits` clamps again independently (defence in depth).
- Modbus write failure: `apply_limits` or `hands_off` fails → log,
  the next tick tries again. The deadband state is invalid after a
  failed write (section 3.1): the device may hold the written values
  although the ACK was lost, so the next tick writes again and the
  device never keeps a limit the agent does not know.

### Shutdown

A process-wide signal listener registers SIGTERM/SIGINT once at startup
and holds the received state, so a signal that arrives at any time —
even during a tick, when no wait is active — ends the loop at the next
await point and is never lost.

SIGTERM/SIGINT triggers `hands_off` before exit. This resets limits to
unrestricted defaults. The agent does not leave its last limits active
across a restart. The release
is best effort: even a broken shutdown signal (watch error) runs the
release before exit, and the exit stays an error. The published status
claims "released" only when the release write succeeded; when the write
fails, the status keeps the last limits — it never claims a release
that did not happen.

## 5. Configuration

The agent reads `/etc/eos-agent/config.toml` on the Linux host.
Copyable examples are in `examples/config/`. **eos-agent owns hardware
settings and runtime controls; EOS owns planning parameters.**

| eos-agent config | EOS config |
| --- | --- |
| `nominal_voltage_v = 307.2` | `capacity_wh` (expansion day!) |
| `max_register_current_a = 38.0` | prices (buy 0.4094, feed-in 0.07) |
| rated charge/discharge W (11674) | discharge stages, horizon |
| grid import/export limits (11000/16000) | adapter traits (discharge limit: on) |
| SoC floor/ceiling + hysteresis, `soc_max_age_s` | measurement key names |
| `read_only`, `polling_interval_s`, `plan_poll_interval_s` | ems interval (300 s), mode |
| MQTT identity prefix (default `eos-agent`), broker | |
| EOS base URL, measurement keys | |

**Expansion day checklist** (README): update `capacity_wh`/related
values in the EOS config AND the matching agent values here, in one
operation. The EOS-host-side battery step (`~/eos-battery.sh 16500`)
belongs to the same operation but lives outside this repo.

A relative `inverter.device_definition_path` resolves against the
directory of the config file (an absolute path stays as it is): the
agent must not depend on the working directory it starts from.

Store secrets in the systemd
`EnvironmentFile=/etc/eos-agent/keys.env`, not in `config.toml`. The
agent needs only `MQTT_PASSWORD` when MQTT authentication is enabled.
The shared keys file also carries `INFLUXDB3_AUTH_TOKEN` for
`eos-timestral-forecast` (§11); see
`examples/config/keys.env.example`.

## 6. MQTT / Home Assistant

The configurable MQTT identity prefix determines the Home Assistant
discovery path, unique IDs, and state topics. It defaults to
`eos-agent`. Changing it registers new entities, so change it
deliberately.

The agent also publishes: `plan_stale`, `read_only` state, last-applied
limits, EOS plan age.

The publish path never waits for the broker. A background task drains a
queue with these rules:

- Keep the latest pending message per topic. When the queue is full,
  drop the oldest non-critical message. Critical messages are never
  dropped or replaced. Older state and status updates may be dropped.
- On publish failure, log and retry after 1 s. Put retained discovery
  messages back into the queue until delivered.
- A device-failure status is critical and uses QoS 1. Do not replace it
  with a newer status before broker confirmation. On failure, requeue it
  and stop the batch so no calm status passes it. State and calm status
  use QoS 0.

A broker outage does not stop the control loop or delay shutdown.

## 7. EOS configuration prerequisites (tickets)

Before/during implementation (on Linux host, via REST + persist):

1. `battery1`: `adapter_supports_discharge_limit = true`,
   `discharge_rates = [0.25, 0.5, 0.75, 1.0]` — otherwise EOS plans only
   binary discharge (the agent applies ceilings, so the trait is honest).
2. **No** `grid_export_rates` — EOS must not plan export (export is an
   inverter-side configuration matter, not this agent's).
3. `interval_sec` stays 3600.
4. Measurement keys (`grid_import_emr_keys`, …) set to the agent's keys.
5. `measurement_max_age_seconds` default (300) acceptable.
6. Reminder: `loadakkudoktor_year_energy_kwh` placeholder (4000) until a
   real value exists.

## 8. Deployment

- Repo `~/src/eos-agent` (this one), cloned to `/home/oleid/src/eos-agent`
  on Linux host, built there (release). The package ships the template
  unit `eos-agent/deb/eos-agent@.service`: it runs
  `/usr/bin/eos-agent --config /etc/eos-agent/config.toml` directly,
  with `User=%i` (the instance `eos-agent@oleid` runs the binary as
  user `oleid`) and `EnvironmentFile=/etc/eos-agent/keys.env`.
- Co-location requirement: the agent needs the same host as the
  inverter's USB serial AND the EOS container; the Linux host
  satisfies both.

## 9. Explicitly out of scope (Phase 1)

- **Grid charging**: register 130 exists but is currently `true` without
  actual grid-charging behaviour (needs further inverter-side
  configuration — investigation deliberately deferred). Agent never
  writes 130; `grid_charge > 0` in plans is warn-only.
- **Forced battery export**: EOS does not plan it (no `grid_export_rates`);
  whether the inverter allows battery export at all / via Modbus is an
  open, non-urgent question.
- Own planner, offline plan comparison tooling, `PowerIntegrator` meter
  source, non-Deye device definitions.
- Inverter-temperature derating input (`<device_id>-temperature-degc`
  to EOS): optional in EOS, currently unused.
- Price-forecast import (`ElecPriceImport`): tariffs stay static in EOS
  (§3.5); the agent does not push forecasts.

## 10. Open questions

- Grid charging: what inverter-side configuration activates it?
- Battery export switching via Modbus: does it exist and if yes how?
- `first_slot_fraction` handling: Phase 1 uses the slot's factor as-is.
  Review this if read-only logs show unexpected behaviour.

## 11. Household load forecasting: eos-timestral-forecast

`eos-timestral-forecast` is a second binary in this workspace: a
one-shot program that computes the household **load forecast** with
the Timestral model and pushes it to EOS. Input variables and covariates are configurable.
A systemd timer starts the program every hour; one program run is one forecast pass. eos-agent
pushes no forecasts; this program supplies the household load
forecast. EOS fetches PV forecasts
with `PVForecastPVNode`; prices remain static in EOS config.

### Architecture

One process runs one forecast pass on **hourly steps**. The model uses
abstract steps, and the EOS import expects hourly mean power, so the
pipeline step is `1h`. Database history is rasterised onto this grid
with `Aggregation::TimeWeightedMean`. Postgres needs to get enabled, untested.
For now disabled because it pulls native-tls/openssl, which the Zig cross-build cannot
use. The `influx3` feature also pulls `csv`; this is acceptable.

### Run semantics (interface contract)

One program run is one forecast pass: compute (start = now floored to
the full hour, 72 hourly steps, quantile select, plausibility checks)
→ push to EOS → exit. There is no loop and no resident process; the
**systemd timer is the cadence source** (every full hour, two minutes
after boot, `Persistent=true`).

- After a **compute failure**: retry the compute inside the run, up
  to `MAX_COMPUTE_ATTEMPTS` = 3, paced by `retry_interval_secs`
  (default 60). A short database outage shall not cost an hour, but a
  failing run must end. After the last failure: log the error and
  exit with an error code.
- After a **push failure**, **transient** (5xx, network, timeout):
  repeat **only the push** with the already-computed payload (no
  recomputation in between), up to `MAX_PUSH_ATTEMPTS` = 5, paced by
  `retry_interval_secs`. After the last failure: log the error and
  exit with an error code.
- After a **permanent rejection** (4xx: 400, 401, 404, 422, … and
  every other status that a retry cannot fix — 1xx, 3xx, and unknown
  codes): do not retry. Log the HTTP status and response body at error
  level, then exit with an error code. The next timer run computes and
  sends a fresh forecast.
- **Exit codes**: 0 = success (compute ok, push ok); != 0 = any
  failure after the in-run retries. The systemd oneshot unit logs the
  code.
- **No disk cache or fallback**: a failed run ends. The next timer run
  starts fresh.
- **Hang guard**: the service sets `TimeoutStartSec=900`, which bounds
  the whole `Type=oneshot` run. `RuntimeMaxSec` does not apply to this
  service type; without `TimeoutStartSec`, the 90 s systemd default
  could stop a slow run. Retry waits are capped at six intervals
  (`MAX_RETRY_INTERVAL_SECS=60`). With assumed compute attempts of
  120 s each and 30 s push timeouts, the worst case is 870 s. There is
  no per-attempt compute timeout, so a slower run may end by SIGTERM.
  The program needs no signal handling because the timer starts each run
  independently.

### Forecast and payload

Per run:

1. `ForecastConfig`: variant (default `m5`), horizon =
   `horizon_hours` steps (default 72 h = 72 steps; one step is one
   hour), history of
   `history_days` (default 16) via `SourceOptions` from/to, `source.to`
   = the **current time floored to the full hour** (exclusive history
   end = first forecast timestamp), step `1h`, timezone from config
   (default `local`), connection + series/covariate names from config.
   The series starts at the **running hour**, not the next hour: EOS
   plans from `floor(run time, slot)` (`core/ems.py`) and demands
   gap-free coverage from that slot (`optimization/request/grid.py`: a
   missing value in the control horizon is a `ValueError`). A series
   that starts one hour later would leave the running slot without a
   value and break every plan. The floor is computed in the configured
   time-zone domain (a fall-back ambiguity resolves to the earliest
   instant; a sub-hour DST gap — for example the 30-minute shift of
   Australia/Lord_Howe — resolves to the last valid hour boundary
   before the gap; in both cases the instant is at or before now);
   `source.to` then lies in the past — the history window ends exactly
   where the forecast begins, and the invariant holds: exclusive
   history end = first forecast timestamp.
2. `forecast_live` runs on a blocking worker (burn inference blocks).
3. **Quantile select**: config `quantile` (f32, default 0.5) picks the
   model quantile level **nearest** to it (deterministic; on an exact
   tie the lower level wins). A model without quantiles is an error.
4. **Hourly values**: one model step is one hour, so the selected
   quantile values pass to the payload 1:1 — there is no
   post-aggregation in the binary. The pipeline rasterises the
   history onto the hourly grid (TimeWeightedMean aggregation; the
   same aggregation semantics apply on the input side). Negative and
   non-finite values are rejected.
   Result: `horizon_hours` hourly values in W (mean power per hour).
5. Payload (the EOS prediction import format):

   ```json
   {
     "start_datetime": "2026-12-13T12:00:00+01:00",
     "interval": "1 hour",
     "loadforecast_power_w": [412.5, 388.0]
   }
   ```

   `start_datetime` is the first full hour (the running hour, floored)
   as **RFC 3339 with an explicit offset**. The explicit offset keeps
   the instant exact: EOS parses a naive string in the host
   container's local time (`core/pydantic.py` →
   `utils/datetimeutil.py`), which would shift the start when the
   container time zone differs from `forecast.timezone` or when a DST
   boundary falls inside the series. The instant must not be lost
   through a naive conversion.

### EOS import contract (verified against the EOS source)

- **Units**: every value is the **mean power in W** over its interval
  (`loadabc.py`). EOS converts to slot energies itself in the
  optimizer (`grid.py`: × `interval_seconds`/3600 → Wh). The program
  delivers no Wh.
- **Alignment**: value *i* gets the timestamp `start_datetime` +
  *i*·`interval`; the timestamp is the **interval start**
  (`core/dataabc.py`). Hourly values are replicated 1:1 onto 900 s
  slots by EOS (`optimization/forecast.py`) — no granularity handling
  is needed on the program side.
- **Coverage**: the control horizon must be gap-free and finite
  (`grid.py`); the tail may be shorter (warning only). 72 h from
  `floor(now)` cover the 24 h control horizon (its slot 0 is the
  running hour) plus the 48 h tail.
- **`force_enable` only bypasses the import check**
  (`server/eos.py`); planning reads only the **enabled** provider.
  `load.provider = "LoadImport"` must be set in the EOS config, else
  the imported data is never used. This step lives in the deploy
  runbook and is a hard prerequisite, not a program concern.

### Push (interface contract)

`PUT {base_url}/v1/prediction/import/LoadImport?force_enable=true`
with the payload as JSON body (reqwest). Include `force_enable=true`
in every push. This allows uploads before switching the provider on.
Any 2xx status is success.

### Error semantics

- Compute failure → retry the compute inside the run (cap 3, retry
  interval); after the cap: log at error level and exit with an error
  code. A model without quantiles, a non-finite or negative value,
  and a database outage all land here.
- Push failure, **transient** (5xx, network, timeout) → repeat the
  push with the same payload (cap 5, retry interval); after the cap:
  log at error level and exit with an error code.
- Push rejection, **permanent** (4xx, and every other status that a
  retry cannot heal — 1xx, 3xx, and unknown codes) → **no retry**:
  log the HTTP status and the answer body at error level (the
  diagnostic goes into the journal; the body is capped at the first
  `MAX_LOG_BODY_BYTES` = 8 KiB, so a huge answer cannot fill the
  memory or the journal) and exit with an error code. The
  push classifies the answer (`PushError`); the run treats the two
  classes differently. The next timer run pushes a **fresh** forecast.
- Every failure path exits with a non-zero code; the systemd oneshot
  unit logs it.

### Configuration

The program reads its own config file
`/etc/eos-agent/eos-timestral-forecast.toml` (named by the service
unit); the file is **not shared** with eos-agent, because the
eos-agent config parser rejects unknown sections, so a `[forecast]`
section in the shared `config.toml` would stop eos-agent. Only a
minimal structure is read; **unknown fields and sections are
ignored**: `[eos] base_url` (same semantics and default as eos-agent)
plus a `[forecast]` section: `variant` (default `m5`), `history_days`
(default 16), `horizon_hours` (default 72; must be in `1..=744` —
`MAX_HORIZON_HOURS` = 24 × 31, one month of hourly steps; a larger
value is the `HorizonTooLarge` config error), `quantile` (default 0.5),
`timezone` (default `local`), `retry_interval_secs` (default 60,
cap 60, the pace of the in-run retry attempts), `database_config`
(path,
relative paths resolve against the config file directory),
`connection` (optional), `target` (series name,
e.g. `verbrauch`), `covariates` (string list, free names like
timestral-cli: `temperature`, `heating`, `time:weekday`,
`time:weekend`). The database config TOML (connections/series/
covariates) is parsed by `forecast-pipeline` itself (see
`examples/config/forecast-db-config.toml`). The
InfluxDB token arrives via `token_env` → `INFLUXDB3_AUTH_TOKEN` from
the process environment (`keys.env` / systemd `EnvironmentFile`),
never from a TOML file.

### Testing

Network- and hardware-free, like the rest of the workspace: config
parsing (defaults, relative path resolution, unknown fields ignored),
quantile select (nearest level, error paths), the floored hour start
(normal day, spring-forward, fall-back, sub-hour DST gap; the start
is never after now), the hourly value check (negative/NaN rejection)
and the 1:1 pass of model values into the payload, payload
serialization (field names, lengths, RFC 3339 start_datetime with an
explicit offset), the run retries (injected compute/push seams +
recording sleeper: one compute and one push on success, the compute
retry cap, the push-only retry without recomputation up to the cap
with the same payload, and the permanent rejection without a retry),
and the push client against a local mock server (method, path, query,
body, status classification).
