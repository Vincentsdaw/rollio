//! Output rendering — colored text / JSON-Lines / summary stats.

use std::collections::HashMap;
use std::io::Write;

use anyhow::Result;
use clap::ValueEnum;
use colored::{Color, Colorize};

use crate::checks::{CheckResult, CheckStatus};
use crate::FileReport;

/// Explanatory caption under each check name (verbose mode).
const CAPTION_COLOR: Color = Color::BrightBlue;
/// Failure/warning detail lines under the caption (verbose mode).
const DETAIL_COLOR: Color = Color::BrightCyan;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, ValueEnum)]
pub enum Format {
    Text,
    Json,
    Summary,
}

#[derive(Debug, Clone, Copy)]
pub struct RenderOptions {
    pub verbose: bool,
    pub color: bool,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            verbose: false,
            color: supports_color(),
        }
    }
}

pub fn render<W: Write>(
    out: &mut W,
    reports: &[FileReport],
    formats: &[Format],
    options: RenderOptions,
) -> Result<()> {
    for (i, fmt) in formats.iter().enumerate() {
        if i > 0 {
            writeln!(out)?;
        }
        match fmt {
            Format::Text => render_text(out, reports, options)?,
            Format::Json => render_json(out, reports)?,
            Format::Summary => render_summary(out, reports, options)?,
        }
    }
    Ok(())
}

fn render_text<W: Write>(
    out: &mut W,
    reports: &[FileReport],
    options: RenderOptions,
) -> Result<()> {
    for (index, report) in reports.iter().enumerate() {
        if index > 0 {
            writeln!(out)?;
        }
        render_file_header(out, report, options)?;
        for check in &report.checks {
            render_check_line(out, check, options)?;
        }
    }
    Ok(())
}

fn render_file_header<W: Write>(
    out: &mut W,
    report: &FileReport,
    options: RenderOptions,
) -> Result<()> {
    let status = if report.error.is_some() {
        status_label(CheckStatus::Error, options.color)
    } else if report.ok {
        status_label(CheckStatus::Pass, options.color)
    } else {
        status_label(CheckStatus::Fail, options.color)
    };
    writeln!(
        out,
        "{} {}  spec={}  {}",
        status,
        report.path.display(),
        report.spec,
        paint(
            format!("{}ms", report.elapsed_ms),
            Color::BrightBlack,
            options.color
        ),
    )?;
    if report.error.is_some() && !options.verbose {
        writeln!(
            out,
            "  {}",
            paint(
                "use --verbose for error details",
                Color::BrightBlack,
                options.color
            )
        )?;
    }
    Ok(())
}

fn render_check_line<W: Write>(
    out: &mut W,
    check: &CheckResult,
    options: RenderOptions,
) -> Result<()> {
    let label = status_label(check.status, options.color);
    let name = if matches!(check.status, CheckStatus::Info) && !check.details.is_empty() {
        if options.verbose {
            check.name.clone()
        } else {
            format!("{}  {}", check.name, check.details.join("; "))
        }
    } else {
        check.name.clone()
    };
    writeln!(out, "  {label}  {name}")?;

    if options.verbose && !check.caption.is_empty() {
        writeln!(
            out,
            "         {}",
            paint(&check.caption, CAPTION_COLOR, options.color)
        )?;
    }

    let show_details = options.verbose && !check.details.is_empty();
    if show_details {
        for detail in &check.details {
            writeln!(
                out,
                "         {}",
                paint(detail, DETAIL_COLOR, options.color)
            )?;
        }
    }
    Ok(())
}

fn render_json<W: Write>(out: &mut W, reports: &[FileReport]) -> Result<()> {
    for r in reports {
        let line = serde_json::to_string(r)?;
        writeln!(out, "{}", line)?;
    }
    Ok(())
}

fn render_summary<W: Write>(
    out: &mut W,
    reports: &[FileReport],
    options: RenderOptions,
) -> Result<()> {
    let total = reports.len();
    let passed = reports.iter().filter(|r| r.ok).count();
    let failed = total - passed;
    let errored = reports.iter().filter(|r| r.error.is_some()).count();

    let mut counts: HashMap<String, usize> = HashMap::new();
    for report in reports {
        for check in &report.checks {
            if matches!(check.status, CheckStatus::Fail | CheckStatus::Error) {
                *counts.entry(check.name.clone()).or_default() += 1;
            }
        }
    }
    let mut top: Vec<(&String, &usize)> = counts.iter().collect();
    top.sort_by(|a, b| b.1.cmp(a.1).then(a.0.cmp(b.0)));

    writeln!(
        out,
        "{}",
        paint("=== summary ===", Color::Cyan, options.color)
    )?;
    writeln!(out, "total:   {}", total)?;
    writeln!(
        out,
        "passed:  {}",
        paint(passed.to_string(), Color::Green, options.color)
    )?;
    writeln!(
        out,
        "failed:  {}",
        paint(failed.to_string(), Color::Red, options.color)
    )?;
    if errored > 0 {
        writeln!(
            out,
            "errored: {}",
            paint(errored.to_string(), Color::Red, options.color)
        )?;
    }
    if !top.is_empty() {
        writeln!(out, "top failed checks:")?;
        for (name, count) in top.iter().take(10) {
            writeln!(out, "  {:>5}x  {}", count, name)?;
        }
    }
    Ok(())
}

fn status_label(status: CheckStatus, use_color: bool) -> String {
    let (text, fg) = match status {
        CheckStatus::Pass => ("PASS", Color::Green),
        CheckStatus::Fail => ("FAIL", Color::Red),
        CheckStatus::Warn => ("WARN", Color::Yellow),
        CheckStatus::Info => ("INFO", Color::Blue),
        CheckStatus::Skip => ("SKIP", Color::BrightBlack),
        CheckStatus::Error => ("ERR ", Color::Red),
    };
    paint(text, fg, use_color)
}

fn paint(text: impl AsRef<str>, color: Color, use_color: bool) -> String {
    if use_color && supports_color() {
        text.as_ref().color(color).to_string()
    } else {
        text.as_ref().to_string()
    }
}

fn supports_color() -> bool {
    std::env::var_os("NO_COLOR").is_none() && std::io::IsTerminal::is_terminal(&std::io::stdout())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_labels_are_fixed_width() {
        for status in [
            CheckStatus::Pass,
            CheckStatus::Fail,
            CheckStatus::Warn,
            CheckStatus::Info,
            CheckStatus::Skip,
            CheckStatus::Error,
        ] {
            assert_eq!(status_label(status, false).len(), 4);
        }
    }
}
