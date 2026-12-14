//! The EOS measurement push (design.md section 3.5).
//!
//! One poll tick pushes the meter counters and the SoC to EOS with
//! `PUT /v1/measurement/value?datetime=<ts>&key=<key>&value=<v>`.
//! The `datetime` parameter is required and is the snapshot's
//! measurement timestamp in UTC, not the push time.
//!
//! Error handling: every channel gets its own request; a failing
//! channel does not stop the others. The push then returns one `Err`
//! that lists every failed channel — the runtime loop logs it and
//! retries the whole push on the next tick (design.md section 4).

use std::time::Duration;

use chrono::{SecondsFormat, Utc};

use crate::config::EosConfig;
use crate::eos::EosHttpClient;
use crate::types::MeterSnapshot;

/// The measurement endpoint of the EOS REST API.
const MEASUREMENT_PATH: &str = "/v1/measurement/value";

/// A push must not hang the loop; the request times out after a few
/// seconds, like the plan fetch.
const PUSH_TIMEOUT: Duration = Duration::from_secs(5);

/// The measurement keys of one push. They must match the EOS device
/// config (`grid_import_emr_keys` and friends, design.md section
/// 3.5).
#[derive(Debug, Clone)]
pub struct MeasurementKeys {
    /// Key of the grid import counter.
    pub grid_import: String,
    /// Key of the grid export counter.
    pub grid_export: String,
    /// Key of the load counter.
    pub load: String,
    /// Key of the PV production counter.
    pub pv_production: String,
    /// Key of the SoC factor (`<device_id>-soc-factor`).
    pub soc: String,
}

impl From<&EosConfig> for MeasurementKeys {
    fn from(config: &EosConfig) -> Self {
        Self {
            grid_import: config.grid_import_key.clone(),
            grid_export: config.grid_export_key.clone(),
            load: config.load_key.clone(),
            pv_production: config.pv_production_key.clone(),
            soc: config.soc_key(),
        }
    }
}

/// Pushes meter counters and SoC of one snapshot to EOS (design.md
/// section 3.5): one request per channel, all with the snapshot's
/// `taken_at` as the `datetime`.
pub struct EosMeasurementPusher {
    http: EosHttpClient,
    keys: MeasurementKeys,
}

impl EosMeasurementPusher {
    /// A pusher for the EOS at `base_url`, with the keys from the
    /// `[eos]` config section.
    pub fn new(base_url: &str, config: &EosConfig) -> Self {
        Self {
            http: EosHttpClient::new(base_url, PUSH_TIMEOUT),
            keys: MeasurementKeys::from(config),
        }
    }

    /// The measurement timestamp: the snapshot's `taken_at`, in UTC
    /// ISO-8601 with the `Z` designator (design.md section 3.5: the
    /// measurement time, not the push time).
    fn measurement_datetime(snapshot: &MeterSnapshot) -> String {
        snapshot
            .taken_at
            .with_timezone(&Utc)
            .to_rfc3339_opts(SecondsFormat::Secs, true)
    }

    /// One channel value as a plain decimal string: fixed six decimal
    /// places, never exponent notation, so the EOS query stays
    /// unambiguous for every counter and factor size.
    fn format_value(value: f64) -> String {
        format!("{value:.6}")
    }

    /// Push one channel; the `Err` text names the channel and the
    /// reason, ready for the loop log.
    async fn push_channel(
        client: &reqwest::Client,
        http: &EosHttpClient,
        datetime: &str,
        key: &str,
        value: f64,
    ) -> Result<(), String> {
        let url = http.url(MEASUREMENT_PATH);
        let response = client
            .put(&url)
            .query(&[
                ("datetime", datetime),
                ("key", key),
                ("value", &Self::format_value(value)),
            ])
            .send()
            .await
            .map_err(|error| format!("cannot push '{key}': {error}"))?;
        let status = response.status();
        if !status.is_success() {
            return Err(format!("push of '{key}' failed: {url} answered {status}"));
        }
        Ok(())
    }

    /// Push counters and SoC of one snapshot. All channels get a
    /// request; if at least one fails, the returned `Err` lists all
    /// failed channels with their reason.
    pub async fn push(&self, snapshot: &MeterSnapshot) -> anyhow::Result<()> {
        let datetime = Self::measurement_datetime(snapshot);
        let client = self.http.client()?;

        let mut failures: Vec<String> = Vec::new();
        let channels: [(&str, f64); 4] = [
            (&self.keys.grid_import, snapshot.counters.grid_import_kwh),
            (&self.keys.grid_export, snapshot.counters.grid_export_kwh),
            (&self.keys.load, snapshot.counters.load_kwh),
            (
                &self.keys.pv_production,
                snapshot.counters.pv_production_kwh,
            ),
        ];
        for (key, value) in channels {
            if let Err(reason) =
                Self::push_channel(&client, &self.http, &datetime, key, value).await
            {
                failures.push(reason);
            }
        }

        // The SoC goes as a 0.0..1.0 factor. An invalid SoC (outside
        // 0..=100 or NaN) is skipped: the guard already treats it as
        // stale, and a wrong factor in EOS is worse than a missed
        // push — the log line tells the operator why.
        let soc_pct = snapshot.soc.soc_pct;
        if (0.0..=100.0).contains(&soc_pct) {
            if let Err(reason) = Self::push_channel(
                &client,
                &self.http,
                &datetime,
                &self.keys.soc,
                soc_pct / 100.0,
            )
            .await
            {
                failures.push(reason);
            }
        } else {
            log::warn!(
                "SoC {soc_pct} is outside 0..=100; the agent pushes no SoC this tick \
                 (key '{}')",
                self.keys.soc
            );
        }

        if !failures.is_empty() {
            anyhow::bail!(
                "EOS measurement push failed on {} channels: {}",
                failures.len(),
                failures.join("; ")
            );
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{MeterCounters, SoCSample};
    use chrono::{DateTime, FixedOffset, TimeZone};
    use std::collections::BTreeMap;
    use std::io::{Read, Write};
    use std::net::TcpListener;
    use std::sync::{Arc, Mutex};

    /// A stub HTTP server on a free local port. It records every
    /// request line and answers with the same canned status.
    fn stub_server(status_line: &'static str) -> (String, Arc<Mutex<Vec<String>>>) {
        let listener = TcpListener::bind("127.0.0.1:0").expect("stub server must bind");
        let addr = listener
            .local_addr()
            .expect("stub server must report its address");
        let requests: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
        let recorded = Arc::clone(&requests);
        std::thread::spawn(move || {
            for stream in listener.incoming() {
                let Ok(mut stream) = stream else {
                    continue;
                };
                let recorded = Arc::clone(&recorded);
                std::thread::spawn(move || {
                    let mut buffer = [0u8; 4096];
                    // One read is enough for these small PUT requests.
                    if stream.read(&mut buffer).is_err() {
                        return;
                    }
                    let request = String::from_utf8_lossy(&buffer);
                    if let Some(line) = request.lines().next() {
                        recorded.lock().expect("record lock").push(line.to_string());
                    }
                    let head =
                        format!("{status_line}\r\ncontent-length: 0\r\nconnection: close\r\n\r\n");
                    // A short-lived client may close before the server
                    // writes its response.
                    if let Err(error) = stream
                        .write_all(head.as_bytes())
                        .and_then(|()| stream.flush())
                    {
                        eprintln!("stub server: client disconnected: {error}");
                    }
                });
            }
        });
        (format!("http://{addr}"), requests)
    }

    fn at(hour: u32, minute: u32, offset_east_hours: i32) -> DateTime<FixedOffset> {
        FixedOffset::east_opt(offset_east_hours * 3600)
            .expect("offset must exist")
            .with_ymd_and_hms(2026, 12, 12, hour, minute, 0)
            .unwrap()
    }

    fn snapshot(taken_at: DateTime<FixedOffset>) -> MeterSnapshot {
        MeterSnapshot {
            counters: MeterCounters {
                grid_import_kwh: 1000.0,
                grid_export_kwh: 2000.0,
                load_kwh: 3000.0,
                pv_production_kwh: 4000.0,
            },
            soc: SoCSample {
                soc_pct: 42.5,
                taken_at,
            },
            pv_w: Some(1000.0),
            load_w: Some(800.0),
            grid_w: Some(-500.0),
            battery_w: Some(-2500.0),
            taken_at,
            sensors: BTreeMap::new(),
        }
    }

    fn pusher(base_url: &str) -> EosMeasurementPusher {
        EosMeasurementPusher::new(base_url, &EosConfig::default())
    }

    /// Decode the percent-escapes of a query value (the datetime
    /// colons arrive as %3A).
    fn decode(value: &str) -> String {
        value.replace("%3A", ":")
    }

    /// The parameters of one recorded request line.
    fn params(request: &str) -> Vec<(String, String)> {
        let query = request
            .split_once('?')
            .expect("request must carry a query")
            .1
            .split(' ')
            .next()
            .expect("query must end the path");
        query
            .split('&')
            .map(|pair| {
                let (key, value) = pair.split_once('=').expect("pair must be key=value");
                (key.to_string(), decode(value))
            })
            .collect()
    }

    #[tokio::test]
    async fn the_push_sends_every_channel_with_the_snapshot_timestamp() {
        let (base_url, requests) = stub_server("HTTP/1.1 200 OK");
        // The reading is +02:00 local; the push must use UTC.
        let taken_at = at(10, 0, 2);
        pusher(&base_url)
            .push(&snapshot(taken_at))
            .await
            .expect("200 answers must push without error");

        let recorded = requests.lock().expect("record lock");
        assert_eq!(recorded.len(), 5, "five channels, one request each");
        let expected_keys = [
            "eos-grid-import",
            "eos-grid-export",
            "eos-load",
            "eos-pv-production",
            "battery1-soc-factor",
        ];
        let expected_values = [
            "1000.000000",
            "2000.000000",
            "3000.000000",
            "4000.000000",
            // SoC 42.5 % becomes the 0.425 factor.
            "0.425000",
        ];
        for (index, request) in recorded.iter().enumerate() {
            assert!(
                request.starts_with("PUT /v1/measurement/value?"),
                "request {index} must be a PUT to the measurement endpoint: {request}"
            );
            let params = params(request);
            let datetime = params
                .iter()
                .find(|(key, _)| key == "datetime")
                .expect("datetime parameter")
                .1
                .clone();
            assert_eq!(
                datetime, "2026-12-12T08:00:00Z",
                "datetime must be taken_at in UTC ISO-8601"
            );
            let key = params
                .iter()
                .find(|(key, _)| key == "key")
                .expect("key parameter")
                .1
                .clone();
            let value = params
                .iter()
                .find(|(key, _)| key == "value")
                .expect("value parameter")
                .1
                .clone();
            assert_eq!(key, expected_keys[index], "channel {index} key");
            assert_eq!(value, expected_values[index], "channel {index} value");
        }
    }

    #[tokio::test]
    async fn a_non_success_status_is_an_error_with_context() {
        let (base_url, _requests) = stub_server("HTTP/1.1 500 Internal Server Error");
        let error = pusher(&base_url)
            .push(&snapshot(at(10, 0, 0)))
            .await
            .expect_err("500 answers must fail the push");
        let text = error.to_string();
        assert!(
            text.contains("500"),
            "the error must carry the status: {text}"
        );
        assert!(
            text.contains("eos-grid-import"),
            "the error must name the failed channel: {text}"
        );
    }

    #[tokio::test]
    async fn one_failing_channel_does_not_stop_the_others() {
        let (base_url, requests) = stub_server("HTTP/1.1 500 Internal Server Error");
        let error = pusher(&base_url)
            .push(&snapshot(at(10, 0, 0)))
            .await
            .expect_err("the push must fail");
        // Every channel still got its request.
        assert_eq!(requests.lock().expect("record lock").len(), 5);
        // The one error lists all failed channels.
        let text = error.to_string();
        for key in [
            "eos-grid-import",
            "eos-grid-export",
            "eos-load",
            "eos-pv-production",
            "battery1-soc-factor",
        ] {
            assert!(text.contains(key), "the error must name '{key}': {text}");
        }
    }

    #[tokio::test]
    async fn an_invalid_soc_is_skipped_not_pushed() {
        for soc_pct in [150.0, -1.0, f64::NAN] {
            let (base_url, requests) = stub_server("HTTP/1.1 200 OK");
            let mut taken = snapshot(at(10, 0, 0));
            taken.soc.soc_pct = soc_pct;
            pusher(&base_url)
                .push(&taken)
                .await
                .expect("a skipped SoC must not fail the push");
            let recorded = requests.lock().expect("record lock");
            assert_eq!(recorded.len(), 4, "SoC {soc_pct} must be skipped");
            assert!(
                !recorded
                    .iter()
                    .any(|request| request.contains("soc-factor")),
                "no SoC request may be sent for {soc_pct}"
            );
        }
    }

    #[test]
    fn the_value_format_never_uses_exponent_notation() {
        assert_eq!(
            EosMeasurementPusher::format_value(1e20),
            "100000000000000000000.000000"
        );
        assert_eq!(EosMeasurementPusher::format_value(0.425), "0.425000");
        assert_eq!(EosMeasurementPusher::format_value(0.0), "0.000000");
    }
}
