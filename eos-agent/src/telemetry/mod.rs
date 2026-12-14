//! MQTT telemetry with Home Assistant discovery (design.md section 6).
//!
//! The module builds Home Assistant discovery and telemetry payloads
//! from one configurable identity prefix (design.md section 6).
//!
//! The payload builders are pure functions; the transport sits behind
//! the [`mqtt::MqttPublisher`] seam, so the tests need no broker.

pub mod mqtt;
