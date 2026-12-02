//! rollio-device-camera-cora: relays `sensor_msgs/Image` +
//! `foxglove_msgs/CompressedVideo` topics from `rollio-cora-bridge`, decodes
//! them locally (no DDS participant) and republishes `CameraFrameHeader` frames
//! on the iceoryx2 bus.
//!
//! Task 8 wires the discovery/setup surface (probe/query/validate). `run` +
//! `selftest` land in Task 9.

use std::error::Error;
use std::path::PathBuf;

use clap::{Args, Parser, Subcommand};

mod config;
mod decode;
mod descriptor;
mod frames;
mod h264_annexb;
mod probe;
mod query;
mod run;
mod selftest;
mod validate;

#[derive(Debug, Parser)]
#[command(name = "rollio-device-camera-cora")]
#[command(
    about = "Cora Image + CompressedVideo → iceoryx2 CameraFrameHeader frames via bridge relay"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    Probe(ProbeArgs),
    Validate(ValidateArgs),
    Query(QueryArgs),
    Run(RunArgs),
    /// Live acceptance harness: relay-subscribe a mount's channels via the
    /// bridge, decode raw-CDR `Image` / `CompressedVideo` frames locally and
    /// report per-channel decoded counts.
    Selftest(SelftestArgs),
}

#[derive(Debug, Clone, Args)]
struct ProbeArgs {
    #[arg(long)]
    json: bool,
}

#[derive(Debug, Clone, Args)]
struct ValidateArgs {
    id: String,
    #[arg(long = "channel-type")]
    channel_types: Vec<String>,
    #[arg(long)]
    json: bool,
}

#[derive(Debug, Clone, Args)]
struct QueryArgs {
    id: String,
    #[arg(long)]
    json: bool,
}

#[derive(Debug, Clone, Args)]
struct RunArgs {
    #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
    config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    config_inline: Option<String>,
    #[arg(long)]
    dry_run: bool,
}

#[derive(Debug, Clone, Args)]
struct SelftestArgs {
    /// Mount id to relay-decode (e.g. `cora-head`).
    #[arg(long)]
    mount: String,
    /// Seconds to count decoded samples for.
    #[arg(long, default_value_t = 3)]
    secs: u64,
}

fn main() -> Result<(), Box<dyn Error>> {
    init_tracing();
    let cli = Cli::parse();
    match cli.command {
        Command::Probe(args) => probe::run(args.json),
        Command::Validate(args) => validate::run(&args.id, &args.channel_types, args.json),
        Command::Query(args) => query::run(&args.id, args.json),
        Command::Run(args) => run::run(run::RunArgs {
            config: args.config,
            config_inline: args.config_inline,
            dry_run: args.dry_run,
        }),
        Command::Selftest(args) => selftest::run(selftest::SelftestArgs {
            mount: args.mount,
            secs: args.secs,
        }),
    }
}

fn init_tracing() {
    let _ = tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .try_init();
}
