//! rollio-device-metadata-cora: relays `sensor_msgs/CameraInfo` +
//! `tf2_msgs/TFMessage` topics from `rollio-cora-bridge`, decodes them locally
//! (no DDS participant) and publishes a latched `RecordingMetadata` snapshot on
//! the iceoryx2 bus (`RECORDING_METADATA_SERVICE`) for the episode assembler to
//! inject into every recorded MCAP.

use std::error::Error;
use std::path::PathBuf;

use clap::{Args, Parser, Subcommand};

mod config;
mod decode;
mod descriptor;
mod ffi;
mod probe;
mod query;
mod run;
mod selftest;
mod state;
mod validate;

const DRIVER_NAME: &str = "metadata-cora";

pub fn driver_name() -> &'static str {
    DRIVER_NAME
}

#[derive(Debug, Parser)]
#[command(name = "rollio-device-metadata-cora")]
#[command(
    about = "Cora sensor_msgs/CameraInfo + tf2_msgs/TFMessage → latched iceoryx2 RecordingMetadata aggregator"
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
    /// P5 live acceptance harness: relay-subscribe up to two topics via the
    /// bridge, decode raw-CDR `CameraInfo` / `TFMessage` frames locally and
    /// report the decoded count.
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
    /// Optional CameraInfo ROS topic to relay-decode.
    #[arg(long = "camera-info")]
    camera_info: Option<String>,
    /// Optional TFMessage ROS topic to relay-decode (e.g. `/tf_static`).
    #[arg(long)]
    tf: Option<String>,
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
            camera_info: args.camera_info,
            tf: args.tf,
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
