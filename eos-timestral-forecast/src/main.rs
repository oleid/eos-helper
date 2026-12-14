//! eos-timestral-forecast: the hourly household load forecast run
//! for the EOS planner (design.md section 12, ADR 0010).
//!
//! The entry point: load the configuration, resolve the Timestral
//! load forecast, and run one forecast pass — compute, push to EOS,
//! exit (design.md section 12). A systemd timer starts the program
//! every hour; one program run is one forecast pass. Exit code 0 =
//! success, != 0 = any failure after the in-run retries. There is no
//! disk cache and no fallback.
//!
//! The tokio runtime stays: the Timestral compute is a blocking model
//! run and executes on a blocking worker (`spawn_blocking`).

mod config;
mod pipeline;
mod push;
mod runner;

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use anyhow::Context;
use async_trait::async_trait;
use clap::Parser;
use log::info;

use crate::config::Config;
use crate::pipeline::{LoadForecast, LoadForecastPayload};
use crate::push::EosForecastPusher;
use crate::runner::{ForecastCompute, ForecastRun, SystemSleeper};

/// Command line arguments.
#[derive(Parser)]
#[command(
    version,
    about = "Compute an hourly household load forecast with Timestral and push it to EOS."
)]
struct Cli {
    /// Path to the configuration file (TOML).
    #[arg(short, long)]
    config: PathBuf,
}

/// Runs Timestral on a blocking worker. Each compute attempt shares
/// the forecast through an `Arc` instead of cloning it.
struct TimestralComputer {
    forecast: Arc<LoadForecast>,
}

#[async_trait]
impl ForecastCompute for TimestralComputer {
    async fn compute(&self) -> anyhow::Result<LoadForecastPayload> {
        // The zone comes from the forecast (its single source of
        // truth); the entry point does not parse the zone again.
        let now = self.forecast.zone().now();
        let forecast = Arc::clone(&self.forecast);
        let payload = tokio::task::spawn_blocking(move || forecast.run(now))
            .await
            .context("the Timestral forecast worker failed")?
            .context("the Timestral load forecast failed")?;
        Ok(payload)
    }
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    // Without RUST_LOG the program logs at info: every compute and
    // push outcome is reported at info/warn level, and systemd sets no
    // RUST_LOG. The env_filter default ("error") would hide all of it.
    // RUST_LOG still overrides the default.
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();
    let cli = Cli::parse();

    let cfg = Config::load(&cli.config)
        .with_context(|| format!("cannot load config '{}'", cli.config.display()))?;

    info!("config loaded and valid: {}", cli.config.display());
    info!(
        "variant = {}, horizon_hours = {}, quantile = {}, timezone = {}",
        cfg.forecast.variant,
        cfg.forecast.horizon_hours,
        cfg.forecast.quantile,
        cfg.forecast.timezone
    );
    info!(
        "database_config = {}, target = {}, covariates = {:?}",
        cfg.forecast.database_config.display(),
        cfg.forecast.target,
        cfg.forecast.covariates
    );
    info!(
        "retry_interval_secs = {}, eos base_url = {}",
        cfg.forecast.retry_interval_secs, cfg.eos.base_url
    );

    let forecast = Arc::new(
        LoadForecast::from_config(&cfg).context("cannot resolve the Timestral load forecast")?,
    );
    info!(
        "every run pushes {} hourly values",
        forecast.hourly_values()
    );

    let compute = Arc::new(TimestralComputer { forecast });
    let pusher = Arc::new(EosForecastPusher::new(&cfg.eos.base_url));

    info!("the forecast run starts");
    let run = ForecastRun::new(
        compute,
        pusher,
        Arc::new(SystemSleeper),
        Duration::from_secs(cfg.forecast.retry_interval_secs),
    );
    run.run().await?;

    info!("the forecast run succeeded");
    Ok(())
}
