//! Rollio PaXini S1610 tactile-array device driver.

use std::error::Error;
use std::path::PathBuf;

use clap::{Args, Parser, Subcommand};

mod config;
mod probe;
mod protocol;
mod query;
mod run;
mod transport;
mod validate;

use config::DRIVER_NAME;

#[derive(Debug, Parser)]
#[command(name = "rollio-device-paxini-high-speed")]
#[command(about = "PaXini S1610 tactile arrays via the high-speed communication board")]
#[command(version = rollio_build_info::VERSION, long_version = rollio_build_info::LONG_VERSION)]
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
}

#[derive(Debug, Clone, Args)]
struct OperatorConfigArgs {
    #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
    config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    config_inline: Option<String>,
}

#[derive(Debug, Clone, Args)]
struct ProbeArgs {
    #[arg(long)]
    json: bool,
    #[command(flatten)]
    operator: OperatorConfigArgs,
}

#[derive(Debug, Clone, Args)]
struct ValidateArgs {
    id: String,
    #[arg(long = "channel-type")]
    channel_types: Vec<String>,
    #[arg(long)]
    json: bool,
    #[command(flatten)]
    operator: OperatorConfigArgs,
}

#[derive(Debug, Clone, Args)]
struct QueryArgs {
    id: String,
    #[arg(long)]
    json: bool,
    #[command(flatten)]
    operator: OperatorConfigArgs,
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

fn main() -> Result<(), Box<dyn Error>> {
    init_tracing();
    let cli = Cli::parse();
    match cli.command {
        Command::Probe(args) => probe::run(
            args.json,
            args.operator.config.as_deref(),
            args.operator.config_inline.as_deref(),
        ),
        Command::Validate(args) => validate::run(
            &args.id,
            &args.channel_types,
            args.json,
            args.operator.config.as_deref(),
            args.operator.config_inline.as_deref(),
        ),
        Command::Query(args) => query::run(
            &args.id,
            args.json,
            args.operator.config.as_deref(),
            args.operator.config_inline.as_deref(),
        ),
        Command::Run(args) => run::run(run::RunArgs {
            config: args.config,
            config_inline: args.config_inline,
            dry_run: args.dry_run,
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
    tracing::debug!(driver = DRIVER_NAME, "driver initialized");
}
