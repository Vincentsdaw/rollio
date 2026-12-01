//! Manual CLI for the iceoryx2 episode control bus.
//!
//! Two subcommands:
//!   * `send` — interactive REPL: keeps the publisher port alive and
//!     publishes an `EpisodeCommand` on each line of stdin. Type
//!     `t`/`trigger` or `a`/`abort` (+ Enter); `q`/`quit`/EOF exits.
//!     The long-lived publisher is required because iceoryx2 zero-copy
//!     samples live in the publisher's shm chunk pool — dropping the
//!     publisher before the subscriber polls recycles the chunk and
//!     loses the sample.
//!   * `watch` — subscribe to both `EpisodeCommand` and `EpisodeStatus`
//!     and print every update until interrupted.
//!
//! Service capacity caps MUST match `controller/src/collect.rs` or
//! iceoryx2 rejects `open_or_create` with `IncompatibleAttributes`.

use std::io::{self, BufRead, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use clap::{Parser, Subcommand};
use iceoryx2::prelude::*;
use rollio_bus::{EPISODE_COMMAND_SERVICE, EPISODE_STATUS_SERVICE};
use rollio_types::messages::{EpisodeCommand, EpisodeStatus};

// Must match controller/src/collect.rs.
const EPISODE_COMMAND_MAX_PUBLISHERS: usize = 4;
const EPISODE_COMMAND_MAX_SUBSCRIBERS: usize = 8;
const EPISODE_COMMAND_MAX_NODES: usize = 8;
const EPISODE_STATUS_MAX_PUBLISHERS: usize = 4;
const EPISODE_STATUS_MAX_SUBSCRIBERS: usize = 8;
const EPISODE_STATUS_MAX_NODES: usize = 8;

#[derive(Parser, Debug)]
#[command(
    name = "rollio-episode-cli",
    about = "Interactively publish EpisodeCommand and watch EpisodeCommand+EpisodeStatus on the iceoryx2 bus.",
    version = rollio_build_info::VERSION,
    long_version = rollio_build_info::LONG_VERSION
)]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand, Debug)]
enum Cmd {
    /// Interactive REPL: read stdin lines, publish EpisodeCommand for each.
    /// Accepts: t|trigger | a|abort | q|quit (or EOF).
    Send,
    /// Subscribe to EpisodeCommand AND EpisodeStatus, print every update.
    Watch {
        /// Poll interval in milliseconds.
        #[arg(long, default_value_t = 50)]
        poll_ms: u64,
        /// Exit after this many combined updates (0 = run until SIGINT).
        #[arg(long, default_value_t = 0)]
        count: u64,
        /// Drop the status-dedup filter — print every status sample as-is.
        #[arg(long, default_value_t = false)]
        raw_status: bool,
    },
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    match cli.cmd {
        Cmd::Send => send_repl(),
        Cmd::Watch {
            poll_ms,
            count,
            raw_status,
        } => watch(poll_ms, count, raw_status),
    }
}

fn parse_line(line: &str) -> ParsedInput {
    match line.trim().to_ascii_lowercase().as_str() {
        "" => ParsedInput::Empty,
        "t" | "trigger" => ParsedInput::Cmd(EpisodeCommand::Trigger),
        "a" | "abort" => ParsedInput::Cmd(EpisodeCommand::Abort),
        "q" | "quit" | "exit" => ParsedInput::Quit,
        "h" | "help" | "?" => ParsedInput::Help,
        other => ParsedInput::Unknown(other.to_string()),
    }
}

enum ParsedInput {
    Empty,
    Cmd(EpisodeCommand),
    Quit,
    Help,
    Unknown(String),
}

fn send_repl() -> Result<()> {
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()
        .context("create iceoryx2 node")?;
    let service_name: ServiceName = EPISODE_COMMAND_SERVICE
        .try_into()
        .context("EPISODE_COMMAND_SERVICE name")?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<EpisodeCommand>()
        .max_publishers(EPISODE_COMMAND_MAX_PUBLISHERS)
        .max_subscribers(EPISODE_COMMAND_MAX_SUBSCRIBERS)
        .max_nodes(EPISODE_COMMAND_MAX_NODES)
        .open_or_create()
        .context("open EpisodeCommand service")?;
    let publisher = service
        .publisher_builder()
        .create()
        .context("create EpisodeCommand publisher")?;

    eprintln!(
        "rollio-episode-cli send REPL ready on {EPISODE_COMMAND_SERVICE}. \
         Commands: t|trigger, a|abort, q|quit, h|help."
    );
    print_prompt();

    let stdin = io::stdin();
    for line in stdin.lock().lines() {
        let line = line.context("read stdin")?;
        match parse_line(&line) {
            ParsedInput::Empty => {}
            ParsedInput::Cmd(cmd) => {
                publisher.send_copy(cmd).context("publish EpisodeCommand")?;
                println!("sent EpisodeCommand::{}", cmd.as_str());
            }
            ParsedInput::Quit => break,
            ParsedInput::Help => print_help(),
            ParsedInput::Unknown(s) => {
                eprintln!("unknown input {s:?}; type 'h' for help");
            }
        }
        print_prompt();
    }
    Ok(())
}

fn print_prompt() {
    eprint!("episode> ");
    let _ = io::stderr().flush();
}

fn print_help() {
    eprintln!(
        "  t, trigger   publish EpisodeCommand::Trigger\n  \
         a, abort     publish EpisodeCommand::Abort\n  \
         q, quit      exit\n  \
         h, help, ?   this help"
    );
}

fn watch(poll_ms: u64, count: u64, raw_status: bool) -> Result<()> {
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;

    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()
        .context("create iceoryx2 node")?;

    let status_service_name: ServiceName = EPISODE_STATUS_SERVICE
        .try_into()
        .context("EPISODE_STATUS_SERVICE name")?;
    let status_service = node
        .service_builder(&status_service_name)
        .publish_subscribe::<EpisodeStatus>()
        .max_publishers(EPISODE_STATUS_MAX_PUBLISHERS)
        .max_subscribers(EPISODE_STATUS_MAX_SUBSCRIBERS)
        .max_nodes(EPISODE_STATUS_MAX_NODES)
        .open_or_create()
        .context("open EpisodeStatus service")?;
    let status_sub = status_service
        .subscriber_builder()
        .create()
        .context("create EpisodeStatus subscriber")?;

    // EpisodeCommand subscriber (passive tap — does not steal from controller;
    // iceoryx2 publish_subscribe fans out a copy per subscriber port).
    let command_service_name: ServiceName = EPISODE_COMMAND_SERVICE
        .try_into()
        .context("EPISODE_COMMAND_SERVICE name")?;
    let command_service = node
        .service_builder(&command_service_name)
        .publish_subscribe::<EpisodeCommand>()
        .max_publishers(EPISODE_COMMAND_MAX_PUBLISHERS)
        .max_subscribers(EPISODE_COMMAND_MAX_SUBSCRIBERS)
        .max_nodes(EPISODE_COMMAND_MAX_NODES)
        .open_or_create()
        .context("open EpisodeCommand service")?;
    let command_sub = command_service
        .subscriber_builder()
        .create()
        .context("create EpisodeCommand subscriber")?;

    eprintln!(
        "watching {EPISODE_COMMAND_SERVICE} + {EPISODE_STATUS_SERVICE} (poll={poll_ms}ms, count={})",
        if count == 0 { "∞".into() } else { count.to_string() }
    );

    let poll = Duration::from_millis(poll_ms);
    let mut last_status: Option<EpisodeStatus> = None;
    let mut seen: u64 = 0;
    let t0 = Instant::now();
    while !stop.load(Ordering::Relaxed) {
        // Drain commands first so we see cause before effect.
        while let Some(sample) = command_sub.receive().context("receive EpisodeCommand")? {
            let cmd: EpisodeCommand = *sample;
            print_command(t0, cmd);
            seen += 1;
            if count != 0 && seen >= count {
                return Ok(());
            }
        }
        while let Some(sample) = status_sub.receive().context("receive EpisodeStatus")? {
            let status: EpisodeStatus = *sample;
            if raw_status || should_print(last_status, status) {
                print_status(t0, status);
                last_status = Some(status);
            }
            seen += 1;
            if count != 0 && seen >= count {
                return Ok(());
            }
        }
        thread::sleep(poll);
    }
    Ok(())
}

fn should_print(last: Option<EpisodeStatus>, cur: EpisodeStatus) -> bool {
    match last {
        None => true,
        Some(prev) => {
            prev.state != cur.state
                || prev.episode_count != cur.episode_count
                || cur.elapsed_ms.saturating_sub(prev.elapsed_ms) >= 500
        }
    }
}

fn print_command(t0: Instant, c: EpisodeCommand) {
    let ms = t0.elapsed().as_millis();
    println!("[{ms:>7}ms] CMD    {}", c.as_str());
}

fn print_status(t0: Instant, s: EpisodeStatus) {
    let ms = t0.elapsed().as_millis();
    println!(
        "[{ms:>7}ms] STATUS state={:<9} count={:<4} elapsed_ms={}",
        s.state.as_str(),
        s.episode_count,
        s.elapsed_ms,
    );
}
