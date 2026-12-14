//! EOS REST endpoint access (design.md section 3.3).
//!
//! The measurement push lives in [`measurement`]; the plan adapter
//! lives in [`crate::plan::eos`]. Both build on the small shared HTTP
//! helper [`EosHttpClient`] below.

pub mod measurement;

use std::time::Duration;

use anyhow::Context;

/// The shared HTTP basis of every EOS request: base URL, timeout, and
/// the two small steps every call needs (build the client, join the
/// URL). It owns no state beyond configuration.
#[derive(Debug, Clone)]
pub(crate) struct EosHttpClient {
    base_url: String,
    timeout: Duration,
}

impl EosHttpClient {
    /// A helper for the EOS at `base_url`; every request times out
    /// after `timeout`.
    pub fn new(base_url: &str, timeout: Duration) -> Self {
        Self {
            base_url: base_url.to_string(),
            timeout,
        }
    }

    /// The full URL of a path under the EOS base URL.
    pub fn url(&self, path: &str) -> String {
        format!("{}{}", self.base_url.trim_end_matches('/'), path)
    }

    /// The HTTP client for one call cycle. A build failure is a config
    /// problem, not a network problem.
    pub fn client(&self) -> anyhow::Result<reqwest::Client> {
        reqwest::Client::builder()
            .timeout(self.timeout)
            .build()
            .context("cannot build the EOS HTTP client")
    }
}
