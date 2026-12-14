//! eos-agent: feed the EOS planner and apply its plans to a battery
//! inverter as limits. The agent plans nothing itself.
//!
//! The entry point loads configuration, builds the device control,
//! plan source, and EOS measurement push, then runs the control loop
//! (design.md section 4) until SIGTERM or SIGINT releases the limits.

mod config;
mod control;
mod eos;

mod modbus;
mod plan;
mod runtime;
mod telemetry;
mod types;

/// End-to-end tests for the control loop.
#[cfg(test)]
#[path = "../tests/e2e/mod.rs"]
mod e2e;

use std::path::PathBuf;

use anyhow::Context;
use clap::Parser;
use log::info;

/// Command line arguments.
#[derive(Parser)]
#[command(
    version,
    about = "Feed the EOS planner and apply its plans to a battery inverter."
)]
struct Cli {
    /// Path to the configuration file (TOML).
    #[arg(short, long)]
    config: PathBuf,
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    env_logger::init();
    let cli = Cli::parse();

    let cfg = config::Config::load(&cli.config)
        .with_context(|| format!("cannot load config '{}'", cli.config.display()))?;

    info!("config loaded and valid: {}", cli.config.display());
    info!(
        "inverter tty = {}, read_only = {}",
        cfg.inverter.tty, cfg.inverter.read_only
    );
    info!(
        "polling_interval_s = {}, plan_poll_interval_s = {}, poll_fail_alarm_s = {}",
        cfg.control.polling_interval_s,
        cfg.control.plan_poll_interval_s,
        cfg.control.poll_fail_alarm_s
    );
    info!(
        "eos base_url = {}, soc key = {}",
        cfg.eos.base_url,
        cfg.eos.soc_key()
    );

    let mut built = runtime::build::build(&cfg)
        .await
        .context("cannot build the runtime components")?;

    info!("the control loop starts");
    built.control_loop.run().await?;

    // Log the final status once at exit.
    let final_status = built.status.snapshot();
    info!(
        "the control loop stopped; final status: read_only = {}, plan_stale = {}, \
         plan_age_s = {:?}, poll failures = {}, device alarm = {}",
        final_status.read_only,
        final_status.status.plan_stale,
        final_status.status.plan_age_s,
        final_status.status.consecutive_poll_failures,
        final_status.status.device_poll_alarm
    );

    Ok(())
}
