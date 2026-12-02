use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::Arc;

use anyhow::{Context, Result};
use clap::Parser;

use crate::batch::{collect_mcaps, run_batch, BatchOptions};
use crate::report::{self, Format, RenderOptions};
use crate::spec::Spec;

#[derive(Parser, Debug)]
#[command(
    version = rollio_build_info::VERSION,
    long_version = rollio_build_info::LONG_VERSION,
    about = "Validate one or many MCAP files against a spec TOML and optional episode-quality rules.",
    long_about = "Validates a single MCAP file or a directory tree of MCAP files. Directory mode \
                  walks recursively for *.mcap and validates each file against the same spec, in \
                  parallel. If --spec is omitted, a complete default episode-quality spec is \
                  generated under /tmp and used for the run.\n\n\
                  A full annotated template lives at utils/mcap-validate/spec_template.toml in \
                  the repo; copy it with --write-spec."
)]
struct Cli {
    /// MCAP file, or directory to walk recursively for *.mcap.
    #[arg(value_name = "PATH")]
    path: Option<PathBuf>,

    /// Per-station / quality spec TOML. If omitted, a default quality spec is generated in /tmp.
    #[arg(long)]
    spec: Option<PathBuf>,

    /// Write the full annotated spec template to PATH and exit.
    #[arg(long, value_name = "PATH")]
    write_spec: Option<PathBuf>,

    /// Output format. Pass multiple times to emit several formats.
    #[arg(long, value_enum, default_values_t = [Format::Text])]
    format: Vec<Format>,

    /// Print failure details and extended quality stats.
    #[arg(short, long)]
    verbose: bool,

    /// Disable ANSI colors even on a terminal.
    #[arg(long)]
    no_color: bool,

    /// Number of worker threads. Defaults to the physical core count.
    #[arg(long)]
    jobs: Option<usize>,

    /// Skip sync_group + tf_pair message-level checks.
    #[arg(long, default_value_t = false)]
    no_constraints: bool,

    /// Stop scheduling new files after the first failure.
    #[arg(long, default_value_t = false)]
    fail_fast: bool,
}

pub fn main() -> ExitCode {
    match real_main() {
        Ok(code) => code,
        Err(e) => {
            eprintln!("error: {:#}", e);
            ExitCode::from(2)
        }
    }
}

fn real_main() -> Result<ExitCode> {
    let cli = Cli::parse();

    if let Some(path) = cli.write_spec {
        Spec::write_template(&path)?;
        eprintln!("wrote spec template: {}", path.display());
        return Ok(ExitCode::from(0));
    }

    let path = cli
        .path
        .context("PATH is required unless --write-spec is used")?;

    let spec_path = match cli.spec {
        Some(path) => path,
        None => {
            let path = PathBuf::from(format!(
                "/tmp/rollio-episode-evaluate-{}.toml",
                std::process::id()
            ));
            Spec::write_default_quality_spec(&path)?;
            eprintln!("generated default quality spec: {}", path.display());
            eprintln!("hint: copy the full template with `mcap-validate --write-spec spec.toml`");
            path
        }
    };

    let spec = Arc::new(
        Spec::load(&spec_path).with_context(|| format!("loading spec {}", spec_path.display()))?,
    );

    let files = collect_mcaps(&path)?;
    if files.is_empty() {
        eprintln!("no .mcap files found under {}", path.display());
        return Ok(ExitCode::from(1));
    }

    let jobs = cli.jobs.unwrap_or_else(|| {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
    });

    let reports = run_batch(
        files,
        Arc::clone(&spec),
        BatchOptions {
            jobs,
            skip_constraints: cli.no_constraints,
            fail_fast: cli.fail_fast,
        },
    )?;

    let render_options = RenderOptions {
        verbose: cli.verbose,
        color: !cli.no_color,
    };

    let stdout = std::io::stdout();
    let mut out = stdout.lock();
    report::render(&mut out, &reports, &cli.format, render_options)?;

    let any_failed = reports.iter().any(|r| !r.ok);
    Ok(if any_failed {
        ExitCode::from(1)
    } else {
        ExitCode::from(0)
    })
}
