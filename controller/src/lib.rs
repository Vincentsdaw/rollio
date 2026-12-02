mod camera_preview;
pub use camera_preview::run as run_camera_preview;
mod cli;
mod collect;
mod cora_bridge;
mod dataset_resume;
mod device_query;
mod discovery;
mod episode;
mod episode_extra;
mod episode_progress;
mod process;
mod runtime_paths;
mod runtime_plan;
mod setup;

use clap::Parser;
pub use process::{ChildSpec, ResolvedCommand, ShutdownTrigger};

pub fn run_cli() -> Result<(), Box<dyn std::error::Error>> {
    let cli = cli::Cli::parse();
    match cli.command {
        cli::Command::Collect(args) => collect::run(args),
        cli::Command::Setup(args) => setup::run(args),
    }
}
