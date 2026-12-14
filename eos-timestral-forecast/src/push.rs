//! The EOS push of one load forecast (design.md section 12).
//!
//! `PUT {base_url}/v1/prediction/import/LoadImport?force_enable=true`
//! with the payload as JSON body; success is any 2xx status.
//! Include `force_enable=true` in every push. It allows uploads before
//! the provider is enabled.
//!
//! Status classification: **2xx** is a success; **5xx** is transient
//! (the run repeats the same payload); every other non-2xx status —
//! **4xx**, and **1xx, 3xx, and exotic codes** — is permanent: a
//! retry with the same payload cannot heal it (a proxy or a
//! base_url feature that answers 3xx would retry forever under a
//! transient class). The run logs the status and the answer body,
//! then ends with an error; the next timer run pushes a fresh
//! forecast.
//!
//! The client does not follow redirects: a 3xx answer reaches the
//! classifier as the 3xx status. The EOS import endpoint is a direct
//! PUT and has no redirect.

use async_trait::async_trait;
use thiserror::Error;

use crate::pipeline::LoadForecastPayload;

/// The prediction import endpoint of the EOS REST API. The provider
/// id is fixed: the load forecast feeds the `LoadImport` provider.
const IMPORT_PATH: &str = "/v1/prediction/import/LoadImport";

/// A push must not hang the run; the request times out after 30
/// seconds, so a stuck connection blocks the retry cadence only for
/// that long (the run repeats the push after the retry interval).
const PUSH_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(30);

/// The most bytes of the answer body the push reads and logs. The
/// EOS rejection reasons are small text; a huge body (for example an
/// HTML error page of a proxy, or a binary body) must not fill the
/// memory or the journal. A longer body is cut at this limit and
/// marked as truncated.
const MAX_LOG_BODY_BYTES: usize = 8 * 1024;

/// The classification of one push rejection (design.md section 12).
#[derive(Debug, Error)]
pub enum PushError {
    /// A status that a retry cannot heal: a **4xx** answer (400,
    /// 401, 404, 422, ...) the EOS rejects, and every **other
    /// non-2xx/5xx** status (1xx, 3xx, exotic codes) — a proxy or a
    /// misconfigured base_url that answers 3xx forever, for example.
    /// A retry with the same, aging payload cannot help any of them.
    /// The run logs the status and the answer body, then ends with
    /// an error: the next timer run computes a **fresh** forecast
    /// and pushes it.
    #[error("the EOS rejected the load forecast with {status}: {body}")]
    Permanent { status: u16, body: String },

    /// A 5xx answer: the push repeats with the same payload after
    /// the retry interval (the confirmed design contract). The
    /// variant carries the status, so the error text names it once.
    #[error("the EOS answered {status}")]
    Transient { status: u16 },

    /// A failure before an HTTP answer: a network error or a timeout
    /// (a reqwest failure). The push repeats the same payload, like
    /// [`PushError::Transient`]: a reqwest failure carries no HTTP
    /// status, so it stays its own variant of the transient class.
    #[error("the push request failed: {0}")]
    Network(#[from] reqwest::Error),
}

/// The seam for the forecast push (design.md section 12): the run
/// pushes the payload. A transient failure (5xx, network, timeout)
/// repeats the push with the same payload after the retry interval;
/// a permanent rejection (4xx and every other status a retry cannot
/// heal, [`PushError::Permanent`]) ends the run: the next timer run
/// computes and pushes a fresh forecast.
#[async_trait]
pub trait ForecastPusher: Send + Sync {
    /// Push one load forecast payload to EOS. The error class drives
    /// the retry: transient (`Transient`, `Network`) repeats,
    /// permanent ends the run.
    async fn push(&self, payload: &LoadForecastPayload) -> Result<(), PushError>;
}

/// The production push: the EOS prediction import over REST.
pub struct EosForecastPusher {
    base_url: String,
}

impl EosForecastPusher {
    /// A pusher for the EOS at `base_url` (the `[eos]` config value,
    /// same semantics as in eos-agent).
    pub fn new(base_url: &str) -> Self {
        Self {
            base_url: base_url.trim_end_matches('/').to_string(),
        }
    }

    /// The full import URL of the push.
    fn import_url(&self) -> String {
        format!("{}{}", self.base_url, IMPORT_PATH)
    }
}

#[async_trait]
impl ForecastPusher for EosForecastPusher {
    async fn push(&self, payload: &LoadForecastPayload) -> Result<(), PushError> {
        // One client per push call (the deliberate design): a systemd
        // oneshot run pushes at most MAX_PUSH_ATTEMPTS times per
        // hour, so the client build cost does not matter, and a fresh
        // client keeps every attempt free of the state of the last
        // attempt. A reqwest build failure maps to the transient
        // class ([`PushError::Network`]) and repeats the same way.
        let client = reqwest::Client::builder()
            .timeout(PUSH_TIMEOUT)
            // The client must not follow redirects: a 3xx answer
            // must reach the status classifier as the 3xx status.
            // reqwest follows redirects by default; a redirect loop
            // would then end as a network error, and the run would
            // retry the same aging payload forever. The EOS import
            // endpoint is a direct PUT and has no redirect, so
            // disabling the redirect policy loses nothing.
            .redirect(reqwest::redirect::Policy::none())
            .build()?;
        // The payload comes from checked finite values (the pipeline
        // rejects non-finite and negative values); a serialization
        // failure is a program fault that no retry heals, so it takes
        // the permanent class and ends the run.
        let body = serde_json::to_string(payload).map_err(|error| PushError::Permanent {
            status: 0,
            body: format!("the load forecast payload cannot be serialized: {error}"),
        })?;
        let url = self.import_url();
        let response = client
            .put(&url)
            .query(&[("force_enable", "true")])
            .header(reqwest::header::CONTENT_TYPE, "application/json")
            .body(body)
            .send()
            .await?;
        let status = response.status();
        if status.is_success() {
            return Ok(());
        }
        if status.is_server_error() {
            // 5xx: a transient failure. The run repeats the same
            // payload after the retry interval; the class needs no
            // answer body, only the status.
            return Err(PushError::Transient {
                status: status.as_u16(),
            });
        }
        // Every other non-2xx status — 4xx, and 1xx, 3xx, and exotic
        // codes — is a permanent rejection: a retry with the same
        // payload cannot heal it (a proxy or a misconfigured base_url
        // that answers 3xx forever would retry the same aging payload
        // forever). The answer body carries the EOS diagnostic (for
        // example the reason of a 4xx rejection); the run logs it
        // into the journal, then ends with an error, and the next
        // timer run pushes a fresh forecast. The read is bounded by
        // [`MAX_LOG_BODY_BYTES`]: a huge body must not fill the
        // memory or the journal.
        let body = read_answer_body(response).await;
        Err(PushError::Permanent {
            status: status.as_u16(),
            body,
        })
    }
}

/// Read the answer body for the journal log, bounded by
/// [`MAX_LOG_BODY_BYTES`]: read the body in chunks and stop at the
/// limit. A body that is longer than the limit is cut at the limit
/// and marked as truncated; the total size is named when the answer
/// carries a `Content-Length` header. Invalid UTF-8 becomes the
/// replacement character, so a binary body stays safe for the log.
async fn read_answer_body(mut response: reqwest::Response) -> String {
    let declared_total = response.content_length();
    let mut bytes: Vec<u8> = Vec::new();
    let mut truncated = false;
    loop {
        match response.chunk().await {
            Ok(Some(chunk)) => {
                if bytes.len() + chunk.len() > MAX_LOG_BODY_BYTES {
                    let room = MAX_LOG_BODY_BYTES - bytes.len();
                    bytes.extend_from_slice(&chunk[..room]);
                    truncated = true;
                    break;
                }
                bytes.extend_from_slice(&chunk);
            }
            Ok(None) => break,
            Err(error) => {
                return format!("(the answer body cannot be read: {error})");
            }
        }
    }
    let text = String::from_utf8_lossy(&bytes);
    if truncated {
        return match declared_total {
            Some(total) => format!("{text}... truncated, {total} bytes total"),
            None => format!("{text}... truncated, more than {MAX_LOG_BODY_BYTES} bytes"),
        };
    }
    text.into_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One recorded request of the mock EOS server.
    #[derive(Debug, Clone)]
    struct Recorded {
        method: String,
        path_and_query: String,
        body: String,
    }

    /// A minimal HTTP/1.1 server on the loopback interface: it records
    /// one request and answers with the configured status.
    async fn mock_server(status: u16) -> (String, tokio::task::JoinHandle<Recorded>) {
        mock_answer(status, "").await
    }

    /// Like [`mock_server`], but the answer carries a body: the 4xx
    /// tests check that the run gets the EOS diagnostic.
    async fn mock_answer(status: u16, answer: &str) -> (String, tokio::task::JoinHandle<Recorded>) {
        mock_answer_with_headers(status, answer, &[]).await
    }

    /// Like [`mock_answer`], but the answer carries extra header
    /// lines: the redirect test sends a Location header.
    async fn mock_answer_with_headers(
        status: u16,
        answer: &str,
        extra_headers: &[(&str, &str)],
    ) -> (String, tokio::task::JoinHandle<Recorded>) {
        // The spawned task needs an owned body and headers ('static).
        let answer = answer.to_string();
        let extra_headers: Vec<(String, String)> = extra_headers
            .iter()
            .map(|(name, value)| ((*name).to_string(), (*value).to_string()))
            .collect();
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
            .await
            .expect("the mock server must bind");
        let addr = listener
            .local_addr()
            .expect("the mock server must have an address");
        let handle = tokio::spawn(async move {
            let (mut stream, _) = listener
                .accept()
                .await
                .expect("the mock server must accept");
            use tokio::io::{AsyncReadExt, AsyncWriteExt};
            let mut buffer = vec![0u8; 8192];
            let read = stream
                .read(&mut buffer)
                .await
                .expect("the mock server must read");
            let text = String::from_utf8_lossy(&buffer[..read]).to_string();
            let mut lines = text.lines();
            let request_line = lines.next().unwrap_or_default().to_string();
            let mut content_length = 0usize;
            for line in lines {
                let line = line.strip_suffix('\r').unwrap_or(line);
                if line.is_empty() {
                    break;
                }
                if let Some((name, value)) = line.split_once(':') {
                    if name.eq_ignore_ascii_case("content-length") {
                        content_length = value.trim().parse().unwrap_or(0);
                    }
                }
            }
            // Read the body to its full length.
            let header_end = text.find("\r\n\r\n").map(|index| index + 4).unwrap_or(read);
            let mut body = text[header_end..].to_string();
            while body.len() < content_length {
                let mut extra = vec![0u8; 8192];
                let extra_read = stream
                    .read(&mut extra)
                    .await
                    .expect("the mock server must read");
                if extra_read == 0 {
                    break;
                }
                body.push_str(&String::from_utf8_lossy(&extra[..extra_read]));
            }
            let mut parts = request_line.split_whitespace();
            let method = parts.next().unwrap_or_default().to_string();
            let path_and_query = parts.next().unwrap_or_default().to_string();
            let mut response = format!(
                "HTTP/1.1 {status} mock\r\nContent-Length: {}\r\nConnection: close\r\n",
                answer.len()
            );
            for (name, value) in &extra_headers {
                response.push_str(name);
                response.push_str(": ");
                response.push_str(value);
                response.push_str("\r\n");
            }
            response.push_str("\r\n");
            response.push_str(&answer);
            stream
                .write_all(response.as_bytes())
                .await
                .expect("the mock server must write");
            stream.shutdown().await.ok();
            Recorded {
                method,
                path_and_query,
                body,
            }
        });
        (format!("http://{addr}"), handle)
    }

    fn payload() -> LoadForecastPayload {
        LoadForecastPayload {
            start_datetime: "2024-12-10 11:00:00".to_string(),
            interval: "1 hour".to_string(),
            loadforecast_power_w: vec![100.0, 200.0],
        }
    }

    #[tokio::test]
    async fn the_push_uses_put_with_force_enable_and_the_json_body() {
        let (base_url, server) = mock_server(200).await;
        let pusher = EosForecastPusher::new(&base_url);
        let payload = payload();
        pusher
            .push(&payload)
            .await
            .expect("a 200 answer must be a success");
        let recorded = server.await.expect("the mock server task must finish");
        assert_eq!(recorded.method, "PUT");
        assert_eq!(
            recorded.path_and_query, "/v1/prediction/import/LoadImport?force_enable=true",
            "the path and the query must match the EOS import endpoint"
        );
        // The body is the payload JSON.
        let body: serde_json::Value =
            serde_json::from_str(&recorded.body).expect("the body must be JSON");
        assert_eq!(body["start_datetime"], "2024-12-10 11:00:00");
        assert_eq!(body["interval"], "1 hour");
        assert_eq!(
            body["loadforecast_power_w"]
                .as_array()
                .expect("array")
                .len(),
            2
        );
    }

    #[tokio::test]
    async fn a_non_2xx_status_is_an_error() {
        let (base_url, server) = mock_server(404).await;
        let pusher = EosForecastPusher::new(&base_url);
        let result = pusher.push(&payload()).await;
        assert!(result.is_err(), "a 404 answer must be an error");
        server.await.expect("the mock server task must finish");
    }

    #[tokio::test]
    async fn a_4xx_answer_is_a_permanent_error_with_the_answer_body() {
        // The 4xx class carries the EOS diagnostic (status + body):
        // the run logs it and ends with an error instead of retrying
        // the same payload; the next timer run pushes a fresh
        // forecast (design.md section 12).
        let (base_url, server) = mock_answer(401, "invalid token").await;
        let pusher = EosForecastPusher::new(&base_url);
        let error = pusher
            .push(&payload())
            .await
            .expect_err("a 401 answer must be an error");
        match &error {
            PushError::Permanent { status, body } => {
                assert_eq!(*status, 401);
                assert!(
                    body.contains("invalid token"),
                    "the error carries the answer body: {body}"
                );
            }
            other => panic!("a 401 must be a permanent push error, got {other:?}"),
        }
        server.await.expect("the mock server task must finish");
    }

    #[tokio::test]
    async fn a_3xx_answer_is_a_permanent_error() {
        // A proxy or a base_url feature that answers 301/302 for
        // every push would retry the same payload forever under a
        // transient classification: the retry never heals it.
        // Every status that is neither 2xx, 4xx, nor 5xx is
        // permanent: the run ends with an error, and the next timer
        // run computes a fresh forecast.
        for status in [301_u16, 302] {
            let (base_url, server) = mock_answer(status, "moved").await;
            let pusher = EosForecastPusher::new(&base_url);
            let error = pusher
                .push(&payload())
                .await
                .expect_err("a 3xx answer must be an error");
            match &error {
                PushError::Permanent {
                    status: reported,
                    body,
                } => {
                    assert_eq!(*reported, status, "the error names the {status} status");
                    assert!(
                        body.contains("moved"),
                        "the error carries the answer body: {body}"
                    );
                }
                other => panic!("a {status} must be a permanent push error, got {other:?}"),
            }
            server.await.expect("the mock server task must finish");
        }
    }

    #[tokio::test]
    async fn a_redirect_answer_is_permanent_and_the_redirect_target_is_not_reached() {
        // The client must not follow redirects: a 3xx with a
        // Location header must reach the status classifier as the
        // 3xx status. If the client followed the redirect, a
        // redirect loop would end as a network error, and the run
        // would retry the same payload forever (design.md section
        // 12). The EOS import endpoint is a direct PUT and has no
        // redirect.
        let (target_url, target_server) = mock_server(200).await;
        let (base_url, answer_server) =
            mock_answer_with_headers(302, "moved", &[("location", target_url.as_str())]).await;
        let pusher = EosForecastPusher::new(&base_url);
        let error = pusher
            .push(&payload())
            .await
            .expect_err("a 302 with a Location header must be an error");
        match &error {
            PushError::Permanent { status, body } => {
                assert_eq!(*status, 302, "the error names the 302 status");
                assert!(
                    body.contains("moved"),
                    "the error carries the answer body: {body}"
                );
            }
            other => {
                panic!("a 302 with a Location header must be a permanent push error, got {other:?}")
            }
        }
        // The proof that the redirect is not followed: the target
        // server gets no request. reqwest follows a redirect inside
        // send(), so a followed redirect would reach the target
        // before push() returns.
        let reached =
            tokio::time::timeout(std::time::Duration::from_millis(250), target_server).await;
        assert!(
            reached.is_err(),
            "the redirect target must not receive a request"
        );
        answer_server
            .await
            .expect("the mock server task must finish");
    }

    #[tokio::test]
    async fn a_huge_answer_body_is_truncated_and_the_log_stays_small() {
        // A proxy error page can be huge: the push reads only the
        // first MAX_LOG_BODY_BYTES of the answer body, so the memory
        // and the journal stay small. The error marks the body as
        // truncated and names the total size of the body.
        let huge = "x".repeat(1024 * 1024);
        let (base_url, _server) = mock_answer(400, &huge).await;
        let pusher = EosForecastPusher::new(&base_url);
        let error = pusher
            .push(&payload())
            .await
            .expect_err("a 400 answer must be an error");
        match &error {
            PushError::Permanent { status, body } => {
                assert_eq!(*status, 400);
                assert!(
                    body.contains("truncated"),
                    "the error marks the body as truncated: {}",
                    &body[..body.len().min(200)]
                );
                assert!(
                    body.contains("1048576 bytes total"),
                    "the error names the total size of the body"
                );
                assert!(
                    body.len() < 16 * 1024,
                    "the logged body stays small: {} bytes",
                    body.len()
                );
            }
            other => panic!("a 400 must be a permanent push error, got {other:?}"),
        }
        // The client stops reading early and closes the connection,
        // so the mock server task may still write or end on the
        // closed connection: the test does not wait for it.
    }

    #[tokio::test]
    async fn a_5xx_answer_is_a_transient_error() {
        // The 5xx class stays a transient failure: the run repeats
        // the push with the same payload after the retry interval.
        // The variant carries the status, and the error text names
        // the status once (no doubled "the EOS answered" line).
        let (base_url, server) = mock_answer(503, "service unavailable").await;
        let pusher = EosForecastPusher::new(&base_url);
        let error = pusher
            .push(&payload())
            .await
            .expect_err("a 503 answer must be an error");
        assert!(
            matches!(error, PushError::Transient { status: 503 }),
            "a 503 must be a transient push error that carries the status, got {error:?}"
        );
        assert_eq!(
            error.to_string(),
            "the EOS answered 503",
            "the error text names the status exactly once"
        );
        server.await.expect("the mock server task must finish");
    }

    #[tokio::test]
    async fn every_5xx_answer_is_transient_with_its_status() {
        // The classification stays exact: transient means 5xx only,
        // and the variant carries the real status.
        for status in [500_u16, 502, 503, 504, 599] {
            let (base_url, server) = mock_answer(status, "").await;
            let pusher = EosForecastPusher::new(&base_url);
            let error = pusher
                .push(&payload())
                .await
                .expect_err("a 5xx answer must be an error");
            match &error {
                PushError::Transient { status: reported } => {
                    assert_eq!(*reported, status, "the error names the {status} status")
                }
                other => panic!("a {status} must be a transient push error, got {other:?}"),
            }
            server.await.expect("the mock server task must finish");
        }
    }

    #[tokio::test]
    async fn a_network_error_is_a_transient_error() {
        // A network failure (here: a refused connection) carries no
        // HTTP status; it maps to the transient class and the run
        // repeats the same payload. Bind a port, drop the listener,
        // and the connection is refused.
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
            .await
            .expect("the mock port must bind");
        let addr = listener
            .local_addr()
            .expect("the port must have an address");
        drop(listener);
        let pusher = EosForecastPusher::new(&format!("http://{addr}"));
        let error = pusher
            .push(&payload())
            .await
            .expect_err("a refused connection must be an error");
        assert!(
            matches!(error, PushError::Network(_)),
            "a network failure is a transient push error, got {error:?}"
        );
    }

    #[tokio::test]
    async fn the_trailing_slash_of_the_base_url_is_tolerated() {
        let (base_url, server) = mock_server(204).await;
        let pusher = EosForecastPusher::new(&format!("{base_url}/"));
        pusher
            .push(&payload())
            .await
            .expect("a 204 answer must be a success");
        let recorded = server.await.expect("the mock server task must finish");
        assert_eq!(
            recorded.path_and_query,
            "/v1/prediction/import/LoadImport?force_enable=true"
        );
    }
}
