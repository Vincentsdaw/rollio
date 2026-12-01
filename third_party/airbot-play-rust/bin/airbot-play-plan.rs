//! `airbot-play-plan` — offline Cartesian-to-joint trajectory planner.
//!
//! Reads a JSON [`PlanRequest`] from `--input` (a file path or `-` for stdin),
//! runs the offline planning pipeline, and writes a JSON [`PlanResponse`] to
//! `--output` (a file path or `-` for stdout).
//!
//! ```text
//! airbot-play-plan --input plan.json --output trajectory.json
//! cat plan.json | airbot-play-plan            # stdin -> stdout
//! ```

use std::fs;
use std::io::{self, Read, Write};
use std::process::ExitCode;

use airbot_play_rust::planning::{self, PlanError, PlanRequest};
use clap::Parser;

#[derive(Debug, Parser)]
#[command(name = "airbot-play-plan")]
#[command(about = "Offline Cartesian-to-joint trajectory planner for the AIRBOT Play arm")]
struct Args {
    /// Input JSON request: a file path, or `-` for stdin.
    #[arg(long, default_value = "-")]
    input: String,
    /// Output JSON response: a file path, or `-` for stdout.
    #[arg(long, default_value = "-")]
    output: String,
    /// Convenience override that forces `avoid_collisions = true` (rejected:
    /// collision avoidance is not supported yet).
    #[arg(long, default_value_t = false)]
    avoid_collisions: bool,
}

fn read_input(source: &str) -> io::Result<String> {
    if source == "-" {
        let mut buffer = String::new();
        io::stdin().read_to_string(&mut buffer)?;
        Ok(buffer)
    } else {
        fs::read_to_string(source)
    }
}

fn write_output(destination: &str, contents: &str) -> io::Result<()> {
    if destination == "-" {
        let mut stdout = io::stdout().lock();
        stdout.write_all(contents.as_bytes())?;
        stdout.write_all(b"\n")?;
        stdout.flush()
    } else {
        fs::write(destination, contents)
    }
}

fn run() -> Result<(), String> {
    let args = Args::parse();

    let raw =
        read_input(&args.input).map_err(|error| format!("reading {}: {error}", args.input))?;
    let mut request: PlanRequest =
        serde_json::from_str(&raw).map_err(|error| format!("parsing request JSON: {error}"))?;
    if args.avoid_collisions {
        request.avoid_collisions = true;
    }

    let response = match planning::plan(&request) {
        Ok(response) => response,
        Err(PlanError::CollisionAvoidanceUnsupported) => {
            return Err("collision avoidance is not supported yet".to_owned());
        }
        Err(error) => return Err(error.to_string()),
    };

    let serialized = serde_json::to_string_pretty(&response)
        .map_err(|error| format!("serializing response JSON: {error}"))?;
    write_output(&args.output, &serialized)
        .map_err(|error| format!("writing {}: {error}", args.output))?;
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("airbot-play-plan: {message}");
            ExitCode::FAILURE
        }
    }
}
