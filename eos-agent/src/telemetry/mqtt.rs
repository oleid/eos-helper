//! The MQTT telemetry service (design.md section 6).
//!
//! Three payload builders, all pure (no broker, no IO):
//!
//! 1. the Home Assistant discovery config: one device with one sensor
//!    component per snapshot channel and per raw sensor of the device
//!    definition (the reference derivation: config mappings first,
//!    then the class heuristics);
//! 2. the state JSON of one tick: the snapshot channels plus the raw
//!    sensor values, flattened (the reference shape);
//! 3. the agent status JSON: `plan_stale`, `read_only`, the last
//!    applied **Limits**, the **EOS** plan age and the device failure
//!    alarm (design.md sections 4 and 6).
//!
//! Every topic, unique ID, and device string derives from the
//! configured prefix.
//!
//! The transport sits behind the [`MqttPublisher`] seam. The
//! control loop publishes through [`QueuedPublisher`]: the queue
//! keeps the latest message per topic in front of the broker-backed
//! publisher, so a tick never waits on the broker. A publish failure
//! is logged by the queue worker and retried (never fatal).

use std::collections::{BTreeMap, VecDeque};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::Context;
use async_trait::async_trait;
use regex::Regex;
use rumqttc::{AsyncClient, MqttOptions, QoS};
use serde::Serialize;
use tokio::sync::Notify;

use crate::config::MqttMapping;
use crate::runtime::control_loop::TelemetryPublisher;
use crate::runtime::status::PublishedStatus;
use crate::types::{MeterSnapshot, RawSensors};

// --- Identity ------------------------------------------------------

/// The identity of one telemetry run (design.md section 6): every
/// topic, unique-id and device string derives from this one prefix.
///
/// The prefix determines the state topic, discovery path, unique IDs,
/// and client ID. A hyphen in the prefix becomes an underscore in
/// unique IDs.
#[derive(Debug, Clone, PartialEq)]
pub struct Identity {
    prefix: String,
}

impl Identity {
    /// The identity for one prefix. The config validates that the
    /// prefix is not empty.
    pub fn new(prefix: &str) -> Self {
        Self {
            prefix: prefix.to_string(),
        }
    }

    /// The prefix as configured, e.g. `eos-agent`.
    pub fn prefix(&self) -> &str {
        &self.prefix
    }

    /// The prefix with every `-` replaced by `_`, for unique IDs.
    pub fn underscored(&self) -> String {
        self.prefix.replace('-', "_")
    }

    /// The prefix in title case; for example, `eos-agent` becomes
    /// `Eos Agent`.
    fn titled(&self) -> String {
        self.prefix
            .split('-')
            .filter(|word| !word.is_empty())
            .map(|word| {
                let mut chars = word.chars();
                match chars.next() {
                    Some(first) => first.to_uppercase().collect::<String>() + chars.as_str(),
                    None => String::new(),
                }
            })
            .collect::<Vec<_>>()
            .join(" ")
    }

    /// The MQTT client ID, which is the configured prefix.
    pub fn client_id(&self) -> &str {
        &self.prefix
    }

    /// The topic of the snapshot state, published on every tick.
    pub fn state_topic(&self) -> String {
        format!("{}/state", self.prefix)
    }

    /// The topic of the agent status, published on every tick.
    pub fn status_topic(&self) -> String {
        format!("{}/status", self.prefix)
    }

    /// The Home Assistant discovery config topic.
    pub fn discovery_topic(&self, discovery_prefix: &str) -> String {
        format!("{}/device/{}/config", discovery_prefix, self.prefix)
    }

    /// The unique-id of one component.
    pub fn unique_id(&self, slug: &str) -> String {
        format!("{}_{}", self.underscored(), slug)
    }

    /// The device id of the discovery payload.
    fn device_ids(&self) -> String {
        format!("{}_inverter", self.underscored())
    }

    /// The device name of the discovery payload.
    fn device_name(&self) -> String {
        format!("{} Inverter", self.titled())
    }

    /// The device manufacturer of the discovery payload.
    fn device_mf(&self) -> String {
        format!("{} Project", self.titled())
    }

    /// The origin URL of the discovery payload.
    fn origin_url(&self) -> String {
        format!("https://github.com/oleid/{}", self.prefix)
    }
}

/// The slug of a sensor name: spaces become underscores and all
/// letters become lowercase (the reference slug function).
fn slug(name: &str) -> String {
    name.replace(' ', "_").to_lowercase()
}

/// The keys of the core channels of the state payload. A raw sensor
/// that slugs to one of these keys stays free: discovery skips the
/// sensor (the core component covers the same value) and the state
/// payload drops it too (one JSON object keeps one key). Both paths
/// use this one rule, so they cannot drift apart.
const CORE_CHANNEL_KEYS: [&str; 5] = [
    "battery_soc",
    "battery_power",
    "pv_production",
    "grid_power",
    "consumption",
];

/// True when the key names a core channel of the state payload.
fn is_core_channel_key(key: &str) -> bool {
    CORE_CHANNEL_KEYS.contains(&key)
}

// --- Class heuristics ----------------------------------------------

/// The classes of one sensor: Home Assistant `device_class`, unit and
/// `state_class`.
///
/// Port of the reference `guess_classes`: the config mappings win
/// (first regex match, top to bottom); without a match the name
/// heuristics decide. All `None` means: the sensor has no known class
/// and gets no component (the reference skips it).
fn guess_classes<'a>(
    name: &str,
    mappings: &'a [(Regex, MqttMapping)],
) -> (Option<&'a str>, Option<&'a str>, Option<&'a str>) {
    // 1. The config mappings, top to bottom (the reference order).
    for (regex, mapping) in mappings {
        if regex.is_match(name) {
            return (
                mapping.device_class.as_deref(),
                mapping.unit.as_deref(),
                mapping.state_class.as_deref(),
            );
        }
    }

    // 2. The name heuristics (the reference order).
    let lower = name.to_lowercase();
    if lower.contains("power") || lower.ends_with("_w") || lower.ends_with(" power") {
        (Some("power"), Some("W"), Some("measurement"))
    } else if lower.contains("energy") || lower.ends_with("_kwh") || lower.ends_with(" energy") {
        (Some("energy"), Some("kWh"), Some("total_increasing"))
    } else if lower.contains("voltage") || lower.ends_with("_v") || lower.ends_with(" voltage") {
        (Some("voltage"), Some("V"), Some("measurement"))
    } else if lower.contains("current") || lower.ends_with("_a") || lower.ends_with(" current") {
        (Some("current"), Some("A"), Some("measurement"))
    } else if lower.contains("temp") || lower.ends_with("_c") || lower.contains("temperature") {
        (Some("temperature"), Some("\u{00b0}C"), Some("measurement"))
    } else if lower.contains("soc") || lower.contains("battery level") || lower.contains("percent")
    {
        (Some("battery"), Some("%"), Some("measurement"))
    } else if lower.contains("frequency") || lower.ends_with("_hz") {
        (Some("frequency"), Some("Hz"), Some("measurement"))
    } else {
        (None, None, None)
    }
}

// --- Home Assistant discovery payloads ------------------------------

/// The Home Assistant MQTT discovery config (the reference struct,
/// 1:1: same field names, same short keys).
#[derive(Debug, Serialize)]
struct HaDiscoveryConfig {
    #[serde(rename = "dev")]
    device: HaDevice,
    #[serde(rename = "o")]
    origin: HaOrigin,
    #[serde(rename = "cmps")]
    components: BTreeMap<String, HaComponent>,
    state_topic: String,
    qos: u8,
}

#[derive(Debug, Serialize)]
struct HaDevice {
    ids: String,
    name: String,
    mf: String,
    mdl: String,
    sw: String,
}

#[derive(Debug, Serialize)]
struct HaOrigin {
    name: String,
    sw: String,
    url: String,
}

#[derive(Debug, Serialize)]
struct HaComponent {
    #[serde(rename = "p")]
    platform: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    device_class: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    unit_of_measurement: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    state_class: Option<String>,
    value_template: String,
    unique_id: String,
    name: String,
}

/// One component: the reference `add_component` (same fields, same
/// value template, unique-id from the identity).
fn add_component(
    components: &mut BTreeMap<String, HaComponent>,
    identity: &Identity,
    slug: &str,
    name: &str,
    device_class: Option<&str>,
    unit: Option<&str>,
    state_class: Option<&str>,
) {
    components.insert(
        slug.to_string(),
        HaComponent {
            platform: "sensor".to_string(),
            device_class: device_class.map(String::from),
            unit_of_measurement: unit.map(String::from),
            state_class: state_class.map(String::from),
            value_template: format!("{{{{ value_json.{} }}}}", slug),
            unique_id: identity.unique_id(slug),
            name: name.to_string(),
        },
    );
}

/// The components of the discovery config (the reference derivation):
/// the five core channels first, then one component per raw sensor
/// whose slug does not collide with a core channel and whose classes
/// are known.
fn discovery_components(
    identity: &Identity,
    sensors: &RawSensors,
    mappings: &[(Regex, MqttMapping)],
) -> BTreeMap<String, HaComponent> {
    let mut components = BTreeMap::new();

    // The core components: the snapshot channels (the reference set).
    add_component(
        &mut components,
        identity,
        "battery_soc",
        "Battery SoC",
        Some("battery"),
        Some("%"),
        Some("measurement"),
    );
    add_component(
        &mut components,
        identity,
        "pv_production",
        "PV Production",
        Some("power"),
        Some("W"),
        Some("measurement"),
    );
    add_component(
        &mut components,
        identity,
        "grid_power",
        "Grid Power",
        Some("power"),
        Some("W"),
        Some("measurement"),
    );
    add_component(
        &mut components,
        identity,
        "consumption",
        "Household Consumption",
        Some("power"),
        Some("W"),
        Some("measurement"),
    );
    add_component(
        &mut components,
        identity,
        "battery_power",
        "Battery Power",
        Some("power"),
        Some("W"),
        Some("measurement"),
    );

    // The raw sensors: one component per sensor of the device
    // definition, with the classes from the mappings or the
    // heuristics.
    for name in sensors.keys() {
        let sensor_slug = slug(name);
        // A raw sensor that slugs to a core channel key adds
        // nothing: the core component covers the same value.
        if is_core_channel_key(&sensor_slug) {
            continue;
        }

        let (device_class, unit, state_class) = guess_classes(name, mappings);
        // No class at all: the reference skips the sensor.
        if device_class.is_none() && unit.is_none() && state_class.is_none() {
            log::info!("sensor '{name}' has no known class; skip the component");
            continue;
        }

        add_component(
            &mut components,
            identity,
            &sensor_slug,
            name,
            device_class,
            unit,
            state_class,
        );
    }

    components
}

/// The discovery config of one snapshot (pure): the components derive
/// from the raw sensor set of the snapshot, as in the reference. The
/// discovery topic itself is the job of the publisher (the config
/// payload does not carry it).
fn discovery_config(
    identity: &Identity,
    sensors: &RawSensors,
    mappings: &[(Regex, MqttMapping)],
) -> HaDiscoveryConfig {
    let components = discovery_components(identity, sensors, mappings);
    HaDiscoveryConfig {
        device: HaDevice {
            ids: identity.device_ids(),
            name: identity.device_name(),
            mf: identity.device_mf(),
            mdl: "Modbus Optimizer".to_string(),
            sw: env!("CARGO_PKG_VERSION").to_string(),
        },
        origin: HaOrigin {
            name: identity.prefix().to_string(),
            sw: env!("CARGO_PKG_VERSION").to_string(),
            url: identity.origin_url(),
        },
        components,
        state_topic: identity.state_topic(),
        qos: 1,
    }
}

// --- State payload ---------------------------------------------------

/// The state JSON of one tick (the reference shape): the snapshot
/// channels in the reference field names, then the raw sensor values,
/// flattened with sanitized keys. A raw sensor that slugs to a core
/// channel key stays out: one JSON object keeps one key.
#[derive(Debug, Serialize)]
struct StatePayload {
    time: i64,
    battery_soc: Option<f64>,
    battery_power: Option<f64>,
    pv_production: Option<f64>,
    grid_power: Option<f64>,
    consumption: Option<f64>,
    #[serde(flatten)]
    raw: BTreeMap<String, serde_json::Value>,
}

/// One sensor value as JSON. A non-finite float becomes `null`: the
/// snapshot can carry NaN from a garbage register reading (types.rs),
/// and an invalid JSON number must not reach the broker.
fn sensor_value_json(value: &device_lib::types::SensorValue) -> serde_json::Value {
    use device_lib::types::SensorValue;
    match value {
        SensorValue::Float(n) => serde_json::Number::from_f64(*n)
            .map_or(serde_json::Value::Null, serde_json::Value::Number),
        SensorValue::Integer(n) => serde_json::Value::Number((*n).into()),
        SensorValue::Unsigned(n) => serde_json::Value::Number((*n).into()),
        SensorValue::Boolean(b) => serde_json::Value::Bool(*b),
        SensorValue::Text(t) => serde_json::Value::String(t.clone()),
        SensorValue::Array(a) => serde_json::Value::Array(
            a.iter()
                .map(|v| serde_json::Value::Number((*v).into()))
                .collect(),
        ),
    }
}

/// A finite value or `None` (which serializes as `null`).
fn finite_or_none(value: Option<f64>) -> Option<f64> {
    value.filter(|n| n.is_finite())
}

/// The state JSON of one tick (pure). The keys of the raw sensors get
/// the reference sanitization: spaces become underscores and all
/// letters become lowercase. A sensor that slugs to a core channel
/// key stays out: the core value is the only one (no duplicate keys).
pub fn state_payload(snapshot: &MeterSnapshot) -> anyhow::Result<String> {
    let raw = snapshot
        .sensors
        .iter()
        .map(|(name, value)| (slug(name), sensor_value_json(value)))
        // A raw sensor that slugs to a core channel key would add a
        // second key with the same name (duplicate keys in one JSON
        // object): the core value stays, the sensor value drops (the
        // same skip rule as the discovery).
        .filter(|(key, _)| !is_core_channel_key(key))
        .collect::<BTreeMap<_, _>>();

    let payload = StatePayload {
        time: snapshot.taken_at.timestamp(),
        battery_soc: finite_or_none(Some(snapshot.soc.soc_pct)),
        battery_power: finite_or_none(snapshot.battery_w),
        pv_production: finite_or_none(snapshot.pv_w),
        grid_power: finite_or_none(snapshot.grid_w),
        consumption: finite_or_none(snapshot.load_w),
        raw,
    };
    serde_json::to_string(&payload).context("cannot serialize the state payload")
}

// --- Status payload --------------------------------------------------

/// The agent status JSON (design.md sections 4 and 6): the runtime
/// state the control loop publishes on every tick.
#[derive(Debug, Serialize)]
pub struct StatusPayload {
    /// True while no active plan exists (missing or expired).
    pub plan_stale: bool,
    /// True while the agent runs in read-only mode (shadow operation).
    pub read_only: bool,
    /// The last applied charge limit in watts, or `null` in the
    /// hands-off state.
    pub charge_limit_w: Option<f64>,
    /// The last applied discharge limit in watts, or `null` in the
    /// hands-off state.
    pub discharge_limit_w: Option<f64>,
    /// The age of the EOS plan in seconds, or `null` without a plan.
    pub plan_age_s: Option<i64>,
    /// True while the device failure alarm is raised.
    pub device_poll_alarm: bool,
}

/// The status JSON of one tick (pure).
pub fn status_payload(status: &PublishedStatus) -> anyhow::Result<String> {
    let limits = status.status.last_limits.as_ref();
    let payload = StatusPayload {
        plan_stale: status.status.plan_stale,
        read_only: status.read_only,
        charge_limit_w: finite_or_none(limits.map(|l| l.charge_limit_w)),
        discharge_limit_w: finite_or_none(limits.map(|l| l.discharge_limit_w)),
        plan_age_s: status.status.plan_age_s,
        device_poll_alarm: status.status.device_poll_alarm,
    };
    serde_json::to_string(&payload).context("cannot serialize the status payload")
}

// --- Broker address --------------------------------------------------

/// Parse the broker URL into host and port (default port 1883). Only
/// the plain `mqtt` scheme is supported; the reference supports plain
/// TCP only too.
pub fn broker_address(broker_url: &str) -> anyhow::Result<(String, u16)> {
    let url = url::Url::parse(broker_url)
        .with_context(|| format!("the MQTT broker URL '{broker_url}' is not valid"))?;
    if url.scheme() != "mqtt" {
        anyhow::bail!(
            "the MQTT broker scheme '{}' is not supported; use mqtt:// (a TLS broker is not supported)",
            url.scheme()
        );
    }
    let host = url
        .host_str()
        .context("the MQTT broker URL has no host")?
        .to_string();
    let port = url.port().unwrap_or(1883);
    Ok((host, port))
}

// --- Transport seams --------------------------------------------------

/// The MQTT transport seam (design.md section 6): one publish call
/// per message. The implementation owns the broker connection;
/// connection loss surfaces as an `Err` on a publish (the rumqttc
/// implementation reconnects on its own).
#[async_trait]
pub trait MqttPublisher: Send + Sync {
    /// Publish one message on `topic`. `retain` marks the message as
    /// retained: the discovery config is retained (QoS 1), the state
    /// and the status are not (QoS 0) — the reference choices.
    async fn publish(&self, topic: &str, payload: &str, retain: bool) -> anyhow::Result<()>;

    /// Publish a message that a newer message on the same topic must
    /// not replace before delivery, and that stays in the queue
    /// until the broker takes it (the device failure alarm status).
    /// The implementation should confirm the delivery: the rumqttc
    /// publisher sends it with QoS 1 (AtLeastOnce), so the broker
    /// confirms it and a lost transfer surfaces as an error. The
    /// default forwards to [`publish`](MqttPublisher::publish):
    /// only the publish queue can hold a message against newer
    /// values and retry it.
    async fn publish_critical(&self, topic: &str, payload: &str) -> anyhow::Result<()> {
        self.publish(topic, payload, false).await
    }
}

/// The rumqttc-backed publisher: one background task drives the
/// event loop. After connection loss the task logs the loss and keeps
/// running; the client reconnects on its own, so a connection loss is
/// never fatal (the loop retries the publish on the next tick).
pub struct RumqttPublisher {
    client: AsyncClient,
    event_loop: tokio::task::JoinHandle<()>,
}

impl RumqttPublisher {
    /// The publisher for one broker. `client_id` is the identity
    /// prefix.
    pub fn new(
        client_id: &str,
        host: &str,
        port: u16,
        username: Option<&str>,
        password: Option<&str>,
    ) -> Self {
        let mut options = MqttOptions::new(client_id, host, port);
        options.set_keep_alive(Duration::from_secs(5));
        // Large discovery payloads need a large packet size (the
        // reference choice).
        options.set_max_packet_size(128 * 1024, u16::MAX as usize);
        if let (Some(user), Some(pass)) = (username, password) {
            options.set_credentials(user, pass);
        }

        let (client, mut eventloop) = AsyncClient::new(options, 10);
        let event_loop = tokio::spawn(async move {
            loop {
                if let Err(error) = eventloop.poll().await {
                    log::error!("the MQTT connection failed: {error}; try again in 5 s");
                    tokio::time::sleep(Duration::from_secs(5)).await;
                }
            }
        });
        Self { client, event_loop }
    }
}

impl Drop for RumqttPublisher {
    fn drop(&mut self) {
        self.event_loop.abort();
    }
}

// --- The publish queue ------------------------------------------------

/// One pending publish: the topic, the payload, the retain flag, and
/// the critical flag. A critical message (the device failure alarm
/// status) is not replaced by a newer message on the same topic and
/// goes back into the queue when the delivery fails, so it reaches
/// the broker before a later value could hide it.
#[derive(Debug, Clone)]
struct PendingMessage {
    topic: String,
    payload: String,
    retain: bool,
    critical: bool,
}

/// Store one message in the pending queue.
///
/// The newest value per topic wins: a newer message replaces an
/// older pending one — but it never replaces a critical message that
/// the broker has not taken yet. The critical message stays in the
/// queue and the newer message goes behind it, so the alarm reaches
/// the broker before the value that would replace it. A full queue
/// drops the oldest non-critical message.
fn insert_pending(pending: &mut VecDeque<PendingMessage>, message: PendingMessage) {
    if message.critical {
        // A newer alarm value replaces the older pending alarm.
        pending.retain(|old| old.topic != message.topic);
    } else {
        // Replace the older pending values, keep an undelivered
        // critical message.
        pending.retain(|old| old.topic != message.topic || old.critical);
    }
    pending.push_back(message);
    if pending.len() > MAX_PENDING {
        // Drop the oldest message that a newer value may replace.
        if let Some(pos) = pending.iter().position(|old| !old.critical) {
            pending.remove(pos);
        }
    }
}

/// The upper bound of the pending messages: when the queue is full
/// the oldest message is dropped (the ring-buffer behaviour).
const MAX_PENDING: usize = 64;

/// The delay of the queue worker between two drains: it also paces
/// the retry of a retained (config) message while the broker is down.
const RETRY_DELAY: Duration = Duration::from_secs(5);

/// The pause between two retry attempts of a requeued message while
/// the broker is down: the broker gets a pause, and a tight retry
/// loop would starve the runtime and flood the log.
const RETRY_PACE: Duration = Duration::from_secs(1);

/// The publish queue in front of a broker-backed publisher: the
/// control loop never waits on the broker (design.md section 6).
///
/// `publish` only stores the message and returns — it never blocks
/// and never fails on a broker outage. The queue keeps the **latest**
/// message per topic: a newer value replaces an older pending one
/// (for the state and the status the last value is the relevant
/// one), and a full queue drops the oldest message. A background
/// task drains the queue to the inner publisher; a failed publish is
/// logged (never fatal), and a retained message (the discovery
/// config) goes back into the queue for the next attempt.
pub struct QueuedPublisher {
    pending: Arc<Mutex<VecDeque<PendingMessage>>>,
    notify: Arc<Notify>,
    event_loop: tokio::task::JoinHandle<()>,
}

impl QueuedPublisher {
    /// Start the queue with one inner publisher: the worker task
    /// drains the queue to the broker.
    pub fn start(inner: Arc<dyn MqttPublisher>) -> Arc<Self> {
        let pending = Arc::new(Mutex::new(VecDeque::new()));
        let notify = Arc::new(Notify::new());
        let event_loop = tokio::spawn(worker(inner, Arc::clone(&pending), Arc::clone(&notify)));
        Arc::new(Self {
            pending,
            notify,
            event_loop,
        })
    }

    /// Store one message: the newest value per topic wins, an
    /// undelivered critical message stays, and a full queue drops
    /// the oldest message (see `insert_pending`).
    fn offer(&self, message: PendingMessage) {
        let mut pending = self
            .pending
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        insert_pending(&mut pending, message);
        self.notify.notify_one();
    }

    /// The number of pending messages (the tests inspect the queue).
    #[cfg(test)]
    fn pending_count(&self) -> usize {
        self.pending
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .len()
    }
}

#[async_trait]
impl MqttPublisher for QueuedPublisher {
    /// Store the message in the queue and return: the call never
    /// waits on the broker and never fails on a broker outage.
    async fn publish(&self, topic: &str, payload: &str, retain: bool) -> anyhow::Result<()> {
        self.offer(PendingMessage {
            topic: topic.to_string(),
            payload: payload.to_string(),
            retain,
            critical: false,
        });
        Ok(())
    }

    /// Store the critical message in the queue: it stays until the
    /// broker takes it and a newer message may not replace it early.
    async fn publish_critical(&self, topic: &str, payload: &str) -> anyhow::Result<()> {
        self.offer(PendingMessage {
            topic: topic.to_string(),
            payload: payload.to_string(),
            retain: false,
            critical: true,
        });
        Ok(())
    }
}

impl Drop for QueuedPublisher {
    fn drop(&mut self) {
        self.event_loop.abort();
    }
}

/// The worker task: drain the queue to the inner publisher. A failed
/// publish is logged (never fatal); a retained message (the
/// discovery config) goes back into the queue for the next attempt.
async fn worker(
    inner: Arc<dyn MqttPublisher>,
    pending: Arc<Mutex<VecDeque<PendingMessage>>>,
    notify: Arc<Notify>,
) {
    loop {
        tokio::select! {
            _ = notify.notified() => {}
            // The timer wakes the worker when a wakeup was ever
            // missed, and it paces the retry loop while the broker
            // is down.
            _ = tokio::time::sleep(RETRY_DELAY) => {}
        }
        let batch: Vec<PendingMessage> = {
            let mut pending = pending
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            pending.drain(..).collect()
        };
        let mut requeued = false;
        let mut messages = batch.into_iter();
        while let Some(message) = messages.next() {
            // The critical message (the alarm status) goes through
            // the critical path: the broker-backed publisher can
            // confirm it (design.md section 6).
            let result = if message.critical {
                inner
                    .publish_critical(&message.topic, &message.payload)
                    .await
            } else {
                inner
                    .publish(&message.topic, &message.payload, message.retain)
                    .await
            };
            if let Err(error) = result {
                log::warn!(
                    "the MQTT publish to '{}' failed; the next attempt follows: {error:#}",
                    message.topic
                );
                if message.retain || message.critical {
                    // The discovery config is idempotent, and the
                    // critical message (the alarm status) must reach
                    // the broker: both go back into the queue until
                    // they are delivered.
                    let critical = message.critical;
                    let mut queue = pending
                        .lock()
                        .unwrap_or_else(|poisoned| poisoned.into_inner());
                    insert_pending(&mut queue, message);
                    requeued = true;
                    if critical {
                        // A failed critical message stops the
                        // batch: the remaining messages stay in the
                        // queue behind it. Otherwise the broker
                        // could see a calm status before the alarm
                        // (design.md section 6).
                        let rest: Vec<PendingMessage> = messages.collect();
                        queue.extend(rest);
                        break;
                    }
                }
            }
        }
        if requeued {
            // The retry follows after the pause, not in a tight
            // loop: the broker gets a pause, the runtime keeps
            // running, and the log stays readable.
            tokio::time::sleep(RETRY_PACE).await;
            notify.notify_one();
        }
    }
}

#[async_trait]
impl MqttPublisher for RumqttPublisher {
    async fn publish(&self, topic: &str, payload: &str, retain: bool) -> anyhow::Result<()> {
        // Retained messages (the discovery config) use QoS 1, the
        // state uses QoS 0 — the same choice as the reference.
        let qos = if retain {
            QoS::AtLeastOnce
        } else {
            QoS::AtMostOnce
        };
        self.client
            .publish(topic, qos, retain, payload)
            .await
            .with_context(|| format!("cannot publish to the topic '{topic}'"))
    }

    /// The alarm status goes with QoS 1 (AtLeastOnce): the broker
    /// confirms it, and a lost transfer surfaces as an error that
    /// puts the message back into the queue. QoS 0 has no
    /// confirmation: a message lost in a broken connection would
    /// vanish without a trace (design.md section 6).
    async fn publish_critical(&self, topic: &str, payload: &str) -> anyhow::Result<()> {
        self.client
            .publish(topic, QoS::AtLeastOnce, false, payload)
            .await
            .with_context(|| format!("cannot publish the alarm to the topic '{topic}'"))
    }
}

// --- The telemetry service --------------------------------------------

/// Compile the config mappings once (the reference compiles them at
/// startup; the config already rejects an invalid regex).
fn compile_mappings(mappings: &[MqttMapping]) -> anyhow::Result<Vec<(Regex, MqttMapping)>> {
    mappings
        .iter()
        .map(|mapping| {
            Regex::new(&mapping.regex)
                .map(|regex| (regex, mapping.clone()))
                .with_context(|| format!("the mapping regex '{}' is not valid", mapping.regex))
        })
        .collect()
}

/// The MQTT telemetry service (design.md section 6): it publishes the
/// discovery config once at startup, then the snapshot state and the
/// agent status on every tick — the reference cadence (the discovery
/// goes with the first snapshot, because the components derive from
/// the raw sensor set).
///
/// A publish failure is returned to the control loop, which logs it
/// and retries on the next tick (never fatal). With the
/// [`QueuedPublisher`] in front of the broker the publish call only
/// offers the message: broker failures surface in the queue worker
/// log, and the retained discovery config is retried there.
/// The discovery stays unsent after a failure, so the next tick
/// retries it too.
pub struct MqttTelemetry {
    identity: Identity,
    discovery_prefix: String,
    discovery_enabled: bool,
    publisher: Arc<dyn MqttPublisher>,
    mappings: Vec<(Regex, MqttMapping)>,
    discovery_sent: AtomicBool,
}

impl MqttTelemetry {
    /// The service for one identity and one transport. Fails only on
    /// an invalid mapping regex (the config validation rejects it
    /// before the build).
    pub fn new(
        identity: Identity,
        discovery_prefix: &str,
        discovery_enabled: bool,
        mappings: Vec<MqttMapping>,
        publisher: Arc<dyn MqttPublisher>,
    ) -> anyhow::Result<Self> {
        Ok(Self {
            identity,
            discovery_prefix: discovery_prefix.to_string(),
            discovery_enabled,
            publisher,
            mappings: compile_mappings(&mappings)?,
            discovery_sent: AtomicBool::new(false),
        })
    }

    /// The discovery config of one snapshot, published as a retained
    /// message (the reference choice).
    async fn publish_discovery(&self, snapshot: &MeterSnapshot) -> anyhow::Result<()> {
        let config = discovery_config(&self.identity, &snapshot.sensors, &self.mappings);
        let payload =
            serde_json::to_string(&config).context("cannot serialize the discovery config")?;
        self.publisher
            .publish(
                &self.identity.discovery_topic(&self.discovery_prefix),
                &payload,
                true,
            )
            .await
    }

    /// The status topic of one status: the alarm status goes as a
    /// critical message, so the queue keeps it until the broker takes
    /// it and a later calm status cannot hide it (design.md sections
    /// 4 and 6).
    async fn send_status(&self, status: &PublishedStatus) -> anyhow::Result<()> {
        let payload = status_payload(status).context("cannot serialize the status")?;
        if status.status.device_poll_alarm {
            self.publisher
                .publish_critical(&self.identity.status_topic(), &payload)
                .await
        } else {
            self.publisher
                .publish(&self.identity.status_topic(), &payload, false)
                .await
        }
    }
}

#[async_trait]
impl TelemetryPublisher for MqttTelemetry {
    /// Publish one successful tick: the discovery config (once), then
    /// the state, then the status. Every step runs even when an
    /// earlier step failed; the first error goes back to the loop,
    /// which logs it and retries on the next tick.
    async fn publish_tick(
        &self,
        snapshot: &MeterSnapshot,
        status: &PublishedStatus,
    ) -> anyhow::Result<()> {
        let mut first_error: Option<anyhow::Error> = None;

        // 1. Discovery: once at startup (design.md section 6).
        if self.discovery_enabled && !self.discovery_sent.load(Ordering::SeqCst) {
            match self.publish_discovery(snapshot).await {
                Ok(()) => {
                    self.discovery_sent.store(true, Ordering::SeqCst);
                    log::info!("Home Assistant discovery sent");
                }
                Err(error) => {
                    if first_error.is_none() {
                        first_error = Some(error);
                    }
                }
            }
        }

        // 2. The state: every tick (design.md section 4 step 3).
        match state_payload(snapshot) {
            Ok(payload) => {
                if let Err(error) = self
                    .publisher
                    .publish(&self.identity.state_topic(), &payload, false)
                    .await
                {
                    if first_error.is_none() {
                        first_error = Some(error);
                    }
                }
            }
            Err(error) => {
                if first_error.is_none() {
                    first_error = Some(error);
                }
            }
        }

        // 3. The status: every tick, alongside (design.md section 6).
        if let Err(error) = self.send_status(status).await {
            if first_error.is_none() {
                first_error = Some(error);
            }
        }

        match first_error {
            Some(error) => Err(error),
            None => Ok(()),
        }
    }

    /// The status on its own (design.md section 4): the control loop
    /// uses it on error ticks when the alarm state changed, so the
    /// alarm reaches MQTT while the device is still down. The state
    /// topic is not touched: no fresh snapshot exists.
    async fn publish_status_only(&self, status: &PublishedStatus) -> anyhow::Result<()> {
        self.send_status(status).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::status::{AgentStatus, StatusShare};
    use crate::types::{ControlLimits, MeterCounters, SoCSample};
    use chrono::{DateTime, FixedOffset, TimeZone, Utc};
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

    fn mapping(regex: &str, device_class: &str, unit: &str, state_class: &str) -> MqttMapping {
        MqttMapping {
            regex: regex.to_string(),
            device_class: Some(device_class.to_string()),
            unit: Some(unit.to_string()),
            state_class: Some(state_class.to_string()),
        }
    }

    fn compiled(mappings: Vec<MqttMapping>) -> Vec<(Regex, MqttMapping)> {
        mappings
            .into_iter()
            .map(|m| {
                (
                    Regex::new(&m.regex).expect("the test regexes must compile"),
                    m,
                )
            })
            .collect()
    }

    /// The fixture sensor set: names from the Deye device definition
    /// (assets/Sunsynk-3phase-device_definition.toml) plus the counter sensors of
    /// the meter config defaults. It exercises every derivation
    /// branch: heuristics, mapping, core-slug collision, no class.
    fn fixture_sensors() -> RawSensors {
        let mut sensors = RawSensors::new();
        sensors.insert(
            "Battery 1 SOC".to_string(),
            device_lib::types::SensorValue::Unsigned(50),
        );
        sensors.insert(
            "Battery 1 power".to_string(),
            device_lib::types::SensorValue::Integer(-1500),
        );
        sensors.insert(
            "Battery 1 temperature".to_string(),
            device_lib::types::SensorValue::Float(25.5),
        );
        sensors.insert(
            "Grid Connected".to_string(),
            device_lib::types::SensorValue::Boolean(true),
        );
        // The slug collides with the core channel `grid_power`: the
        // discovery skips it (the reference does too).
        sensors.insert(
            "Grid power".to_string(),
            device_lib::types::SensorValue::Integer(300),
        );
        sensors.insert(
            "Inverter frequency".to_string(),
            device_lib::types::SensorValue::Float(50.01),
        );
        sensors.insert(
            "Load power".to_string(),
            device_lib::types::SensorValue::Integer(800),
        );
        sensors.insert(
            "PV1 voltage".to_string(),
            device_lib::types::SensorValue::Float(412.3),
        );
        // No heuristic class; the mapping below gives it one.
        sensors.insert(
            "Total Grid Import".to_string(),
            device_lib::types::SensorValue::Unsigned(12345),
        );
        sensors
    }

    fn fixture_snapshot() -> MeterSnapshot {
        MeterSnapshot {
            counters: MeterCounters {
                grid_import_kwh: 12345.0,
                grid_export_kwh: 0.0,
                load_kwh: 8000.0,
                pv_production_kwh: 6000.0,
            },
            soc: SoCSample {
                soc_pct: 50.0,
                taken_at: at(base_unix()),
            },
            pv_w: Some(1200.0),
            load_w: Some(800.0),
            grid_w: Some(300.0),
            battery_w: Some(-1500.0),
            taken_at: at(base_unix()),
            sensors: fixture_sensors(),
        }
    }

    fn fixture_published_status() -> PublishedStatus {
        PublishedStatus {
            read_only: true,
            status: AgentStatus {
                plan_stale: false,
                last_limits: Some(ControlLimits {
                    charge_limit_w: 11674.0,
                    discharge_limit_w: 5837.0,
                    grid_charge_limit_w: None,
                }),
                plan_age_s: Some(600),
                consecutive_poll_failures: 0,
                device_poll_alarm: false,
            },
        }
    }

    /// The mapping of the fixture: every `Total ...` sensor (the
    /// counter sensors) becomes an energy counter.
    fn fixture_mappings() -> Vec<(Regex, MqttMapping)> {
        compiled(vec![mapping("^Total", "energy", "kWh", "total_increasing")])
    }

    // --- Identity ----------------------------------------------------

    fn default_config_identity() -> Identity {
        let config = crate::config::Config::parse_str(
            r#"[inverter]
device_definition_path = "assets/Sunsynk-3phase-device_definition.toml"
"#,
        )
        .expect("minimal config must be valid");
        Identity::new(&config.mqtt.topic_prefix)
    }

    #[test]
    fn default_config_prefix_drives_topics_and_unique_ids() {
        let identity = default_config_identity();
        assert_eq!(identity.prefix(), "eos-agent");
        assert_eq!(identity.state_topic(), "eos-agent/state");
        assert_eq!(
            identity.discovery_topic("homeassistant"),
            "homeassistant/device/eos-agent/config"
        );
        assert_eq!(identity.status_topic(), "eos-agent/status");
        assert_eq!(identity.client_id(), "eos-agent");
        assert_eq!(identity.unique_id("battery_soc"), "eos_agent_battery_soc");
        assert_eq!(identity.titled(), "Eos Agent");
    }

    // --- Class heuristics ----------------------------------------------

    #[test]
    fn the_heuristics_class_the_name_families() {
        let no_mappings: Vec<(Regex, MqttMapping)> = Vec::new();
        let cases = [
            ("Load power", "power", "W", "measurement"),
            ("Inverter frequency", "frequency", "Hz", "measurement"),
            ("PV1 voltage", "voltage", "V", "measurement"),
            ("PV1 current", "current", "A", "measurement"),
            (
                "Battery 1 temperature",
                "temperature",
                "\u{00b0}C",
                "measurement",
            ),
            ("Battery 1 SOC", "battery", "%", "measurement"),
        ];
        for (name, class, unit, state_class) in cases {
            assert_eq!(
                guess_classes(name, &no_mappings),
                (Some(class), Some(unit), Some(state_class)),
                "wrong classes for '{name}'"
            );
        }
    }

    #[test]
    fn an_unknown_name_has_no_class() {
        let no_mappings: Vec<(Regex, MqttMapping)> = Vec::new();
        assert_eq!(
            guess_classes("Grid Connected", &no_mappings),
            (None, None, None)
        );
    }

    #[test]
    fn the_first_matching_mapping_wins() {
        let mappings = compiled(vec![
            mapping("Total Grid", "energy", "kWh", "total_increasing"),
            mapping(".*", "power", "W", "measurement"),
        ]);
        assert_eq!(
            guess_classes("Total Grid Import", &mappings),
            (Some("energy"), Some("kWh"), Some("total_increasing"))
        );
        // The fallback mapping catches everything else.
        assert_eq!(
            guess_classes("Load power", &mappings),
            (Some("power"), Some("W"), Some("measurement"))
        );
    }

    // --- Discovery payload ----------------------------------------------

    #[test]
    fn the_eos_agent_discovery_config_carries_the_default_identity() {
        let identity = default_config_identity();
        let config = discovery_config(&identity, &fixture_sensors(), &fixture_mappings());
        let json = serde_json::to_value(&config).expect("the config must serialize");
        assert_eq!(json["dev"]["ids"], "eos_agent_inverter");
        assert_eq!(json["dev"]["name"], "Eos Agent Inverter");
        assert_eq!(json["dev"]["mf"], "Eos Agent Project");
        assert_eq!(json["dev"]["mdl"], "Modbus Optimizer");
        assert_eq!(json["o"]["name"], "eos-agent");
        assert_eq!(json["o"]["url"], "https://github.com/oleid/eos-agent");
        assert_eq!(
            json["cmps"]["battery_soc"]["unique_id"],
            "eos_agent_battery_soc"
        );
        assert_eq!(
            json["cmps"]["battery_soc"]["value_template"],
            "{{ value_json.battery_soc }}"
        );
        assert_eq!(json["cmps"]["battery_soc"]["p"], "sensor");
        assert_eq!(json["state_topic"], "eos-agent/state");
        assert_eq!(json["qos"], 1);
    }

    #[test]
    fn the_discovery_skips_a_core_slug_collision_and_a_classless_sensor() {
        let identity = Identity::new("eos-agent");
        let no_mappings: Vec<(Regex, MqttMapping)> = Vec::new();
        let components = discovery_components(&identity, &fixture_sensors(), &no_mappings);
        // `Grid power` slugs to the core slug `grid_power`: the core
        // component stays the only one.
        assert_eq!(components["grid_power"].name, "Grid Power");
        assert_eq!(components["grid_power"].unique_id, "eos_agent_grid_power");
        // `Grid Connected` has no class: no component.
        assert!(!components.contains_key("grid_connected"));
        // Without the mapping, `Total Grid Import` has no class
        // either: no component.
        assert!(!components.contains_key("total_grid_import"));
    }

    // --- State payload ---------------------------------------------------

    #[test]
    fn the_state_json_carries_the_channels_and_the_flat_sensors() {
        let json = state_payload(&fixture_snapshot()).expect("the state must serialize");
        // The reference field names and order, then the raw sensors
        // flattened with sanitized keys in slug order. The `Grid
        // power` sensor slugs to the core key `grid_power`: the core
        // value stays, the sensor value drops (no duplicate key).
        let expected = format!(
            r#"{{"time":{},"battery_soc":50.0,"battery_power":-1500.0,"pv_production":1200.0,"grid_power":300.0,"consumption":800.0,"battery_1_power":-1500,"battery_1_soc":50,"battery_1_temperature":25.5,"grid_connected":true,"inverter_frequency":50.01,"load_power":800,"pv1_voltage":412.3,"total_grid_import":12345}}"#,
            base_unix()
        );
        assert_eq!(json, expected);
    }

    #[test]
    fn the_state_json_keeps_one_key_for_a_core_slug_collision() {
        let mut snapshot = fixture_snapshot();
        // A sensor that slugs to the core channel key `battery_soc`:
        // the discovery skips it; the state payload must not add a
        // second `battery_soc` key (one JSON object, one key).
        snapshot.sensors.insert(
            "Battery soc".to_string(),
            device_lib::types::SensorValue::Float(11.0),
        );
        let json = state_payload(&snapshot).expect("the state must serialize");
        // The key appears exactly once and carries the core value.
        assert_eq!(json.matches(r#""battery_soc""#).count(), 1);
        let value: serde_json::Value = serde_json::from_str(&json).expect("the JSON must be valid");
        assert_eq!(value["battery_soc"], 50.0);
    }

    #[test]
    fn a_missing_channel_publishes_null_not_a_made_up_zero() {
        let mut snapshot = fixture_snapshot();
        snapshot.grid_w = None;
        snapshot.battery_w = None;
        let json = state_payload(&snapshot).expect("the state must serialize");
        assert!(json.contains(r#""grid_power":null"#));
        assert!(json.contains(r#""battery_power":null"#));
    }

    #[test]
    fn a_non_finite_value_becomes_null() {
        let mut snapshot = fixture_snapshot();
        // A garbage register reading can make the SoC NaN (types.rs).
        snapshot.soc.soc_pct = f64::NAN;
        snapshot.sensors.insert(
            "Battery 2 temperature".to_string(),
            device_lib::types::SensorValue::Float(f64::INFINITY),
        );
        let json = state_payload(&snapshot).expect("the state must serialize");
        assert!(json.contains(r#""battery_soc":null"#));
        assert!(json.contains(r#""battery_2_temperature":null"#));
        // The JSON must stay parseable.
        serde_json::from_str::<serde_json::Value>(&json).expect("the JSON must be valid");
    }

    // --- Status payload ----------------------------------------------------

    #[test]
    fn the_status_json_carries_the_runtime_state() {
        let json = status_payload(&fixture_published_status()).expect("the status must serialize");
        let expected = r#"{"plan_stale":false,"read_only":true,"charge_limit_w":11674.0,"discharge_limit_w":5837.0,"plan_age_s":600,"device_poll_alarm":false}"#;
        assert_eq!(json, expected);
    }

    #[test]
    fn the_hands_off_status_publishes_null_limits() {
        let published = PublishedStatus {
            read_only: false,
            status: AgentStatus::default(),
        };
        let json = status_payload(&published).expect("the status must serialize");
        let expected = r#"{"plan_stale":false,"read_only":false,"charge_limit_w":null,"discharge_limit_w":null,"plan_age_s":null,"device_poll_alarm":false}"#;
        assert_eq!(json, expected);
    }

    // --- Broker address ------------------------------------------------------

    #[test]
    fn the_broker_url_gives_host_and_port() {
        assert_eq!(
            broker_address("mqtt://127.0.0.1:1883").expect("the URL must parse"),
            ("127.0.0.1".to_string(), 1883)
        );
        // No port: the MQTT default.
        assert_eq!(
            broker_address("mqtt://localhost").expect("the URL must parse"),
            ("localhost".to_string(), 1883)
        );
    }

    #[test]
    fn a_non_mqtt_broker_url_is_rejected() {
        assert!(broker_address("https://broker:1883").is_err());
        assert!(broker_address("not a url").is_err());
    }

    // --- The telemetry service -----------------------------------------------

    /// A fake publisher: records every attempt (topic, payload,
    /// retain) and can fail on demand.
    #[derive(Clone, Default)]
    struct RecordingPublisher {
        records: Arc<Mutex<Vec<(String, String, bool)>>>,
        failing: Arc<AtomicBool>,
    }

    impl RecordingPublisher {
        fn records(&self) -> Vec<(String, String, bool)> {
            self.records.lock().expect("lock").clone()
        }
        fn set_failing(&self, failing: bool) {
            self.failing.store(failing, Ordering::SeqCst);
        }
    }

    #[async_trait]
    impl MqttPublisher for RecordingPublisher {
        async fn publish(&self, topic: &str, payload: &str, retain: bool) -> anyhow::Result<()> {
            self.records.lock().expect("lock").push((
                topic.to_string(),
                payload.to_string(),
                retain,
            ));
            if self.failing.load(Ordering::SeqCst) {
                return Err(anyhow::anyhow!("the broker is not reachable"));
            }
            Ok(())
        }
    }

    fn telemetry(publisher: RecordingPublisher) -> MqttTelemetry {
        MqttTelemetry::new(
            Identity::new("eos-agent"),
            "homeassistant",
            true,
            vec![mapping("^Total", "energy", "kWh", "total_increasing")],
            Arc::new(publisher),
        )
        .expect("the service must build")
    }

    /// A fake publisher that blocks while the test holds its gate
    /// (the broker is down) and records every delivered message.
    #[derive(Clone)]
    struct GatePublisher {
        gate: Arc<tokio::sync::Mutex<()>>,
        received: Arc<Mutex<Vec<(String, String)>>>,
        started: Arc<Notify>,
    }

    impl GatePublisher {
        fn new() -> (Self, Arc<tokio::sync::Mutex<()>>) {
            let gate = Arc::new(tokio::sync::Mutex::new(()));
            let publisher = Self {
                gate: gate.clone(),
                received: Arc::new(Mutex::new(Vec::new())),
                started: Arc::new(Notify::new()),
            };
            (publisher, gate)
        }

        fn received(&self) -> Vec<(String, String)> {
            self.received.lock().expect("lock").clone()
        }
    }

    #[async_trait]
    impl MqttPublisher for GatePublisher {
        async fn publish(&self, topic: &str, payload: &str, _retain: bool) -> anyhow::Result<()> {
            // The permit marks "a publish is in progress": the test
            // uses it to know that the worker took the queue.
            self.started.notify_one();
            let _hold = self.gate.lock().await;
            self.received
                .lock()
                .expect("lock")
                .push((topic.to_string(), payload.to_string()));
            Ok(())
        }
    }

    /// Wait until the fake publisher delivered `count` messages; the
    /// bounded wait keeps the test free of long sleeps.
    async fn wait_for_delivered(publisher: &GatePublisher, count: usize) {
        for _ in 0..500 {
            if publisher.received().len() >= count {
                return;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        panic!("the publisher did not deliver {count} messages");
    }

    #[tokio::test]
    async fn the_queue_keeps_the_latest_value_per_topic() {
        let (publisher, gate) = GatePublisher::new();
        let queued = QueuedPublisher::start(Arc::new(publisher.clone()));

        // The broker is blocked: the worker takes the first messages
        // and waits at the gate.
        let hold = gate.lock().await;

        // Two state values before the worker runs: the older one is
        // dropped (the latest value per topic wins).
        queued
            .publish("eos-agent/state", "v1", false)
            .await
            .expect("the offer must work");
        queued
            .publish("eos-agent/state", "v2", false)
            .await
            .expect("the offer must work");
        queued
            .publish("eos-agent/status", "s1", false)
            .await
            .expect("the offer must work");

        // The permit fires when the worker publishes: the queue is
        // drained and the worker waits at the gate.
        publisher.started.clone().notified().await;

        // A newer state value replaces the pending one while the
        // broker stays blocked.
        queued
            .publish("eos-agent/state", "v3", false)
            .await
            .expect("the offer must work");
        assert_eq!(queued.pending_count(), 1);

        // The broker recovers: the old value v1 never goes out, the
        // values at the block (v2, s1) go out, and the newest value
        // v3 follows.
        drop(hold);
        wait_for_delivered(&publisher, 3).await;
        let payloads: Vec<String> = publisher
            .received()
            .into_iter()
            .map(|(_, payload)| payload)
            .collect();
        assert_eq!(
            payloads,
            vec!["v2".to_string(), "s1".to_string(), "v3".to_string()],
            "the newest value per topic wins and the recovery delivers it"
        );
    }

    #[tokio::test]
    async fn a_blocked_broker_does_not_block_the_tick() {
        let (publisher, gate) = GatePublisher::new();
        // The hold keeps the broker blocked for the whole test.
        let _hold = gate.lock().await;
        let queued = QueuedPublisher::start(Arc::new(publisher.clone()));
        let service = MqttTelemetry::new(
            Identity::new("eos-agent"),
            "homeassistant",
            true,
            vec![],
            queued,
        )
        .expect("the service must build");

        // The tick only offers the messages: it returns although the
        // broker never answers.
        let result = tokio::time::timeout(
            Duration::from_secs(2),
            service.publish_tick(&fixture_snapshot(), &fixture_published_status()),
        )
        .await
        .expect("the tick must not wait on the blocked broker");
        result.expect("the offer never fails");
    }

    #[tokio::test]
    async fn a_retained_message_is_retried_until_it_is_delivered() {
        /// The broker fails the first publish, then recovers.
        #[derive(Default)]
        struct FailOncePublisher {
            attempts: std::sync::atomic::AtomicUsize,
            delivered: Mutex<Vec<(String, String)>>,
        }

        #[async_trait]
        impl MqttPublisher for FailOncePublisher {
            async fn publish(
                &self,
                topic: &str,
                payload: &str,
                _retain: bool,
            ) -> anyhow::Result<()> {
                let attempt = self.attempts.fetch_add(1, Ordering::SeqCst);
                if attempt == 0 {
                    return Err(anyhow::anyhow!("the broker is not reachable"));
                }
                self.delivered
                    .lock()
                    .expect("lock")
                    .push((topic.to_string(), payload.to_string()));
                Ok(())
            }
        }

        impl FailOncePublisher {
            fn delivered_count(&self) -> usize {
                self.delivered.lock().expect("lock").len()
            }
        }

        let publisher = Arc::new(FailOncePublisher::default());
        let queued = QueuedPublisher::start(publisher.clone());
        let service = MqttTelemetry::new(
            Identity::new("eos-agent"),
            "homeassistant",
            true,
            vec![],
            queued,
        )
        .expect("the service must build");
        service
            .publish_tick(&fixture_snapshot(), &fixture_published_status())
            .await
            .expect("the offer never fails");

        // The retained discovery config fails at the first attempt;
        // the worker puts it back and delivers it on a later attempt.
        // All three messages land (state, status, discovery retry).
        for _ in 0..500 {
            if publisher.delivered_count() >= 3 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        let delivered = publisher.delivered.lock().expect("lock");
        assert!(
            delivered.len() >= 3,
            "all three messages are delivered after the retry"
        );
        assert!(
            delivered
                .iter()
                .any(|(topic, _)| topic.ends_with("/config")),
            "the discovery config is delivered after the retry"
        );
    }

    #[tokio::test]
    async fn the_first_tick_sends_the_discovery_then_state_and_status() {
        let publisher = RecordingPublisher::default();
        let service = telemetry(publisher.clone());
        let snapshot = fixture_snapshot();
        let status = fixture_published_status();

        service
            .publish_tick(&snapshot, &status)
            .await
            .expect("the publish must succeed");

        let records = publisher.records();
        assert_eq!(records.len(), 3);
        assert_eq!(records[0].0, "homeassistant/device/eos-agent/config");
        assert!(records[0].2, "the discovery config is retained");
        assert_eq!(records[1].0, "eos-agent/state");
        assert!(!records[1].2);
        assert_eq!(records[2].0, "eos-agent/status");
        assert!(!records[2].2);
        // The discovery payload carries the identity and the state
        // payload the fixture channels.
        assert!(records[0].1.contains("eos_agent_battery_soc"));
        assert!(records[1].1.contains(r#""battery_soc":50.0"#));
        assert!(records[2].1.contains(r#""plan_stale":false"#));
    }

    #[tokio::test]
    async fn the_discovery_goes_once_and_the_state_goes_every_tick() {
        let publisher = RecordingPublisher::default();
        let service = telemetry(publisher.clone());
        let snapshot = fixture_snapshot();
        let status = fixture_published_status();

        service
            .publish_tick(&snapshot, &status)
            .await
            .expect("the publish must succeed");
        service
            .publish_tick(&snapshot, &status)
            .await
            .expect("the publish must succeed");

        let records = publisher.records();
        assert_eq!(records.len(), 5);
        // One discovery at startup, then state + status per tick.
        let discovery_count = records
            .iter()
            .filter(|(topic, _, _)| topic.ends_with("/config"))
            .count();
        assert_eq!(discovery_count, 1);
        let state_count = records
            .iter()
            .filter(|(topic, _, _)| topic.ends_with("/state"))
            .count();
        assert_eq!(state_count, 2);
    }

    #[tokio::test]
    async fn a_publish_failure_is_not_fatal_and_the_next_tick_retries() {
        let publisher = RecordingPublisher::default();
        publisher.set_failing(true);
        let service = telemetry(publisher.clone());
        let snapshot = fixture_snapshot();
        let status = fixture_published_status();

        let result = service.publish_tick(&snapshot, &status).await;
        assert!(result.is_err(), "a failing broker must report an error");

        // The next tick retries: the discovery stays unsent after a
        // failure, so all three messages go again.
        publisher.set_failing(false);
        service
            .publish_tick(&snapshot, &status)
            .await
            .expect("the retry must succeed");

        let records = publisher.records();
        assert_eq!(records.len(), 6);
        assert!(records[0].2); // discovery, failed
        assert!(records[3].2); // discovery, retried
        assert_eq!(records[5].0, "eos-agent/status");
    }

    #[tokio::test]
    async fn a_disabled_discovery_publishes_only_state_and_status() {
        let publisher = RecordingPublisher::default();
        let service = MqttTelemetry::new(
            Identity::new("eos-agent"),
            "homeassistant",
            false,
            Vec::new(),
            Arc::new(publisher.clone()),
        )
        .expect("the service must build");

        service
            .publish_tick(&fixture_snapshot(), &fixture_published_status())
            .await
            .expect("the publish must succeed");

        let records = publisher.records();
        assert_eq!(records.len(), 2);
        assert_eq!(records[0].0, "eos-agent/state");
        assert_eq!(records[1].0, "eos-agent/status");
    }

    #[test]
    fn an_invalid_mapping_regex_ends_the_build() {
        let publisher = RecordingPublisher::default();
        let result = MqttTelemetry::new(
            Identity::new("eos-agent"),
            "homeassistant",
            true,
            vec![mapping("[unclosed", "power", "W", "measurement")],
            Arc::new(publisher),
        );
        assert!(result.is_err());
    }

    /// A broker the test gates: while the gate is closed every
    /// publish fails at once (the broker is down); when the gate
    /// opens, the publishes succeed and the messages land in the
    /// delivered log.
    #[derive(Clone, Default)]
    struct GatedBroker {
        open: Arc<AtomicBool>,
        delivered: Arc<Mutex<Vec<(String, String)>>>,
    }

    #[async_trait]
    impl MqttPublisher for GatedBroker {
        async fn publish(&self, topic: &str, payload: &str, _retain: bool) -> anyhow::Result<()> {
            if !self.open.load(Ordering::SeqCst) {
                return Err(anyhow::anyhow!("the broker is down"));
            }
            self.delivered
                .lock()
                .expect("lock")
                .push((topic.to_string(), payload.to_string()));
            Ok(())
        }
    }

    #[tokio::test]
    async fn the_alarm_status_reaches_the_broker_before_a_calm_status_replaces_it() {
        let broker = GatedBroker {
            open: Arc::new(AtomicBool::new(false)),
            delivered: Arc::new(Mutex::new(Vec::new())),
        };
        let queued = QueuedPublisher::start(Arc::new(broker.clone()));
        let service = MqttTelemetry::new(
            Identity::new("eos-agent"),
            "homeassistant",
            false, // no discovery: state + status only
            Vec::new(),
            queued,
        )
        .expect("the service must build");

        // The alarm tick: the status carries device_poll_alarm: true.
        // The broker stays down over the next ticks: the alarm
        // message must survive in the queue and on failed delivery,
        // until the broker takes it.
        let mut alarm = fixture_published_status();
        alarm.status.device_poll_alarm = true;
        service
            .publish_tick(&fixture_snapshot(), &alarm)
            .await
            .expect("the offer must succeed");

        tokio::time::sleep(Duration::from_millis(50)).await;
        let calm = fixture_published_status();
        service
            .publish_tick(&fixture_snapshot(), &calm)
            .await
            .expect("the offer must succeed");

        broker.open.store(true, Ordering::SeqCst);
        service
            .publish_tick(&fixture_snapshot(), &calm)
            .await
            .expect("the offer must succeed");

        for _ in 0..200 {
            let both_landed = {
                let delivered = broker.delivered.lock().expect("lock");
                delivered
                    .iter()
                    .filter(|(topic, _)| topic.ends_with("/status"))
                    .count()
                    >= 2
            };
            if both_landed {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        let delivered = broker.delivered.lock().expect("lock");
        let statuses: Vec<&(String, String)> = delivered
            .iter()
            .filter(|(topic, _)| topic.ends_with("/status"))
            .collect();
        let alarm_pos = statuses
            .iter()
            .position(|(_, payload)| payload.contains(r#""device_poll_alarm":true"#))
            .expect("the alarm status reaches the broker after the outage: see the status log");
        let calm_pos = statuses
            .iter()
            .rposition(|(_, payload)| payload.contains(r#""device_poll_alarm":false"#))
            .expect("the calm status lands");
        assert!(
            alarm_pos < calm_pos,
            "the alarm goes out before the calm status that would replace it"
        );
    }

    /// A broker that fails its first publish and delivers every
    /// later one: the test builds the order window of one batch —
    /// the critical message fails, the message behind it would
    /// succeed.
    #[derive(Clone, Default)]
    struct FirstFailingBroker {
        attempts: Arc<std::sync::atomic::AtomicUsize>,
        delivered: Arc<Mutex<Vec<(String, String)>>>,
    }

    #[async_trait]
    impl MqttPublisher for FirstFailingBroker {
        async fn publish(&self, topic: &str, payload: &str, _retain: bool) -> anyhow::Result<()> {
            let attempt = self.attempts.fetch_add(1, Ordering::SeqCst);
            if attempt == 0 {
                return Err(anyhow::anyhow!("the first publish fails"));
            }
            self.delivered
                .lock()
                .expect("lock")
                .push((topic.to_string(), payload.to_string()));
            Ok(())
        }
    }

    #[tokio::test]
    async fn a_failed_critical_publish_holds_the_rest_of_the_batch() {
        let broker = FirstFailingBroker::default();
        let queued = QueuedPublisher::start(Arc::new(broker.clone()));

        // Both messages land in the queue before the worker wakes
        // (the offers never yield on the current thread): one batch
        // holds the critical alarm and the calm status behind it.
        queued
            .publish_critical("dev/status", r#"{"device_poll_alarm":true}"#)
            .await
            .expect("the critical offer must succeed");
        queued
            .publish("dev/status", r#"{"device_poll_alarm":false}"#, false)
            .await
            .expect("the offer must succeed");

        // The first attempt fails (the alarm); the retry follows
        // after the 1 s pace and delivers both, alarm first.
        for _ in 0..300 {
            let both_landed = broker.delivered.lock().expect("lock").len() >= 2;
            if both_landed {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        let delivered = broker.delivered.lock().expect("lock");
        assert_eq!(delivered.len(), 2, "both messages reach the broker");
        assert!(
            delivered[0].1.contains(r#""device_poll_alarm":true"#),
            "the alarm goes out first: the failed critical message holds the batch"
        );
        assert!(
            delivered[1].1.contains(r#""device_poll_alarm":false"#),
            "the calm status follows the alarm"
        );
    }

    #[test]
    fn the_status_share_feeds_the_status_payload() {
        // The StatusShare of the control loop is the source of the
        // status payload: one consistent snapshot per read.
        let share = StatusShare::new(true);
        share.publish(AgentStatus {
            plan_stale: true,
            last_limits: None,
            plan_age_s: None,
            consecutive_poll_failures: 2,
            device_poll_alarm: true,
        });
        let json = status_payload(&share.snapshot()).expect("the status must serialize");
        let expected = r#"{"plan_stale":true,"read_only":true,"charge_limit_w":null,"discharge_limit_w":null,"plan_age_s":null,"device_poll_alarm":true}"#;
        assert_eq!(json, expected);
    }

    // --- The critical path and the QoS of the alarm -------------------

    /// A fake inner publisher: records whether a message arrived
    /// through the normal path or through the critical path.
    #[derive(Clone, Default)]
    struct PathRecordingPublisher {
        normal: Arc<Mutex<Vec<String>>>,
        critical: Arc<Mutex<Vec<String>>>,
    }

    impl PathRecordingPublisher {
        fn normal(&self) -> Vec<String> {
            self.normal.lock().expect("lock").clone()
        }
        fn critical(&self) -> Vec<String> {
            self.critical.lock().expect("lock").clone()
        }
    }

    #[async_trait]
    impl MqttPublisher for PathRecordingPublisher {
        async fn publish(&self, _topic: &str, payload: &str, _retain: bool) -> anyhow::Result<()> {
            self.normal.lock().expect("lock").push(payload.to_string());
            Ok(())
        }
        async fn publish_critical(&self, _topic: &str, payload: &str) -> anyhow::Result<()> {
            self.critical
                .lock()
                .expect("lock")
                .push(payload.to_string());
            Ok(())
        }
    }

    #[tokio::test]
    async fn the_worker_sends_the_alarm_through_the_critical_path() {
        let inner = PathRecordingPublisher::default();
        let queued = QueuedPublisher::start(Arc::new(inner.clone()));

        queued
            .publish_critical("eos-agent/status", r#"{"device_poll_alarm":true}"#)
            .await
            .expect("the offer must succeed");
        queued
            .publish("eos-agent/state", "{}", false)
            .await
            .expect("the offer must succeed");

        // Wait until both messages left the queue.
        for _ in 0..500 {
            let both = !inner.normal().is_empty() && !inner.critical().is_empty();
            if both {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert_eq!(
            inner.critical(),
            vec![r#"{"device_poll_alarm":true}"#.to_string()],
            "the alarm goes through the critical path: the broker- backed publisher can confirm it"
        );
        assert_eq!(
            inner.normal(),
            vec!["{}".to_string()],
            "the state stays on the normal path"
        );
    }

    /// A minimal MQTT broker stub for the QoS test: it answers
    /// CONNECT with CONNACK and records every PUBLISH packet
    /// (topic and QoS). It speaks just enough MQTT 3.1.1 for the
    /// test — no real broker is needed (design.md § Testing).
    /// One record per PUBLISH packet: the topic and the QoS.
    type BrokerLog = Arc<Mutex<Vec<(String, u8)>>>;

    fn stub_broker() -> (u16, BrokerLog) {
        use std::io::{Read, Write};
        use std::net::TcpListener;

        let listener = TcpListener::bind("127.0.0.1:0").expect("the stub broker must bind");
        let port = listener
            .local_addr()
            .expect("the stub broker must report its port")
            .port();
        let published: BrokerLog = Arc::new(Mutex::new(Vec::new()));
        let sink = Arc::clone(&published);
        std::thread::spawn(move || {
            for stream in listener.incoming() {
                let Ok(mut stream) = stream else {
                    continue;
                };
                let sink = Arc::clone(&sink);
                std::thread::spawn(move || {
                    // A dead connection ends the session; the stub
                    // does not run forever.
                    let _ = stream.set_read_timeout(Some(Duration::from_secs(2)));
                    loop {
                        let mut header = [0u8; 1];
                        if stream.read_exact(&mut header).is_err() {
                            return;
                        }
                        // The remaining length is a varint.
                        let mut multiplier = 1u32;
                        let mut length = 0usize;
                        loop {
                            let mut byte = [0u8; 1];
                            if stream.read_exact(&mut byte).is_err() {
                                return;
                            }
                            length += ((byte[0] & 0x7f) as usize) * multiplier as usize;
                            if byte[0] & 0x80 == 0 {
                                break;
                            }
                            multiplier *= 128;
                        }
                        let mut body = vec![0u8; length];
                        if length > 0 && stream.read_exact(&mut body).is_err() {
                            return;
                        }
                        match header[0] >> 4 {
                            1 => {
                                // CONNECT: answer with CONNACK
                                // (accepted, no session).
                                if stream.write_all(&[0x20, 0x02, 0x00, 0x00]).is_err() {
                                    return;
                                }
                            }
                            3 => {
                                // PUBLISH: record topic and QoS.
                                let qos = (header[0] >> 1) & 0x03;
                                if body.len() < 2 {
                                    continue;
                                }
                                let topic_len = u16::from_be_bytes([body[0], body[1]]) as usize;
                                if body.len() < 2 + topic_len {
                                    continue;
                                }
                                let topic =
                                    String::from_utf8_lossy(&body[2..2 + topic_len]).to_string();
                                sink.lock().expect("lock").push((topic, qos));
                                // A QoS 1 packet waits for PUBACK;
                                // send it so the client clears the
                                // in-flight slot.
                                if qos == 1 && body.len() >= 2 + topic_len + 2 {
                                    let mut puback = vec![0x40, 0x02];
                                    puback
                                        .extend_from_slice(&body[2 + topic_len..2 + topic_len + 2]);
                                    let _ = stream.write_all(&puback);
                                }
                            }
                            _ => {}
                        }
                    }
                });
            }
        });
        (port, published)
    }

    #[tokio::test]
    async fn the_alarm_publish_uses_qos_1_on_the_wire() {
        let (port, published) = stub_broker();
        let publisher = RumqttPublisher::new("qos-test", "127.0.0.1", port, None, None);

        publisher
            .publish_critical("eos-agent/status", r#"{"device_poll_alarm":true}"#)
            .await
            .expect("the critical publish must succeed");
        publisher
            .publish("eos-agent/state", "{}", false)
            .await
            .expect("the state publish must succeed");

        // Wait until both packets reached the stub broker.
        for _ in 0..500 {
            let both = published.lock().expect("lock").len() >= 2;
            if both {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        let records = published.lock().expect("lock").clone();
        let alarm = records
            .iter()
            .find(|(topic, _)| topic.ends_with("/status"))
            .expect("the alarm packet reaches the stub broker");
        let state = records
            .iter()
            .find(|(topic, _)| topic.ends_with("/state"))
            .expect("the state packet reaches the stub broker");
        assert_eq!(
            alarm.1, 1,
            "the alarm status goes with QoS 1 (AtLeastOnce): the broker confirms it"
        );
        assert_eq!(state.1, 0, "the state stays QoS 0: the reference choice");
    }
}
