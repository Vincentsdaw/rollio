//! Emits compile-time build metadata as `rustc-env` vars consumed by
//! [`src/lib.rs`]:
//!
//!   * `ROLLIO_BUILD_PROFILE` — cargo's build profile (`debug` / `release`).
//!   * `ROLLIO_BUILD_TIME`    — ISO-8601 timestamp of the build.
//!
//! `ROLLIO_BUILD_TIME` prefers an externally injected value so a packaging
//! run can make `--version`, the `.deb` `build-provenance.txt`, and the
//! Nero wheel asset all report the same instant. Resolution order:
//!   1. `ROLLIO_BUILD_TIME` (preformatted ISO-8601 string, used verbatim).
//!   2. `SOURCE_DATE_EPOCH` (Unix seconds; the reproducible-builds knob) —
//!      rendered as UTC so the result stays builder-timezone independent.
//!   3. The current wall-clock time at compile, in the build host's local
//!      timezone with a numeric offset (e.g. `2026-06-03T00:39:00+08:00`),
//!      falling back to UTC if the local zone can't be determined.

use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

fn main() {
    let profile = std::env::var("PROFILE").unwrap_or_else(|_| "unknown".to_string());
    println!("cargo:rustc-env=ROLLIO_BUILD_PROFILE={profile}");

    let build_time = build_time();
    println!("cargo:rustc-env=ROLLIO_BUILD_TIME={build_time}");

    let version = rollio_version();
    println!("cargo:rustc-env=ROLLIO_VERSION={version}");

    println!("cargo:rerun-if-env-changed=ROLLIO_VERSION");
    println!("cargo:rerun-if-env-changed=ROLLIO_BUILD_TIME");
    println!("cargo:rerun-if-env-changed=SOURCE_DATE_EPOCH");
    // Re-derive the git version when HEAD or the tag set moves.
    if let Some(git_dir) = git_dir() {
        println!("cargo:rerun-if-changed={}/HEAD", git_dir.display());
        println!("cargo:rerun-if-changed={}/refs/tags", git_dir.display());
    }
}

/// Single git-derived version (setuptools_scm-style), kept in lockstep with
/// `buildlib/version.py`. Precedence: injected `ROLLIO_VERSION` > `git describe`
/// > committed `VERSION` file > `0.0.0`.
fn rollio_version() -> String {
    if let Ok(injected) = std::env::var("ROLLIO_VERSION") {
        if !injected.trim().is_empty() {
            return injected;
        }
    }
    if let Some(v) = git_describe_version() {
        return v;
    }
    if let Some(v) = version_file() {
        return v;
    }
    "0.0.0".to_string()
}

fn git_describe_version() -> Option<String> {
    let out = Command::new("git")
        .args(["describe", "--tags", "--long", "--dirty", "--always"])
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let described = String::from_utf8(out.stdout).ok()?.trim().to_string();
    if described.is_empty() {
        return None;
    }
    Some(render_describe(&described))
}

/// Parse `git describe --tags --long --dirty` output into a semver string:
///   v1.2.0-0-gSHA            -> 1.2.0            (exact tag, clean)
///   v1.2.0-7-gSHA[-dirty]    -> 1.2.0-dev.7+gSHA[.dirty]
/// Anything else (e.g. a bare commit hash with no tags) falls back to a
/// 0.0.0 dev string carrying the raw token so the binary still reports a sha.
fn render_describe(described: &str) -> String {
    let (core, dirty) = match described.strip_suffix("-dirty") {
        Some(rest) => (rest, true),
        None => (described, false),
    };
    let parts: Vec<&str> = core.rsplitn(3, '-').collect();
    // rsplitn yields reversed: [g<sha>, <dist>, <base...>]
    if parts.len() == 3 {
        let sha = parts[0];
        if let (Ok(dist), true) = (parts[1].parse::<u32>(), sha.starts_with('g')) {
            let base = parts[2].trim_start_matches('v');
            if is_semver(base) {
                if dist == 0 && !dirty {
                    return base.to_string();
                }
                let local = if dirty {
                    format!("{sha}.dirty")
                } else {
                    sha.to_string()
                };
                return format!("{base}-dev.{dist}+{local}");
            }
        }
    }
    // No usable tag: synthesize a dev version off 0.0.0 carrying the token.
    let token = core.trim_start_matches('v');
    let local = if dirty {
        format!("g{token}.dirty")
    } else {
        format!("g{token}")
    };
    format!("0.0.0-dev.0+{local}")
}

fn is_semver(s: &str) -> bool {
    let parts: Vec<&str> = s.split('.').collect();
    parts.len() == 3
        && parts
            .iter()
            .all(|p| !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit()))
}

fn version_file() -> Option<String> {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()?
        .join("VERSION");
    let raw = std::fs::read_to_string(path).ok()?;
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        None
    } else {
        Some(trimmed.to_string())
    }
}

fn git_dir() -> Option<std::path::PathBuf> {
    let out = Command::new("git")
        .args(["rev-parse", "--git-dir"])
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let dir = String::from_utf8(out.stdout).ok()?.trim().to_string();
    if dir.is_empty() {
        return None;
    }
    let path = std::path::PathBuf::from(&dir);
    if path.is_absolute() {
        Some(path)
    } else {
        Some(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(path))
    }
}

fn build_time() -> String {
    if let Ok(injected) = std::env::var("ROLLIO_BUILD_TIME") {
        if !injected.trim().is_empty() {
            return injected;
        }
    }
    // SOURCE_DATE_EPOCH is defined as UTC seconds; keep it UTC so the stamp
    // is identical regardless of which timezone the builder sits in.
    if let Ok(epoch) = std::env::var("SOURCE_DATE_EPOCH") {
        if let Ok(secs) = epoch.trim().parse::<u64>() {
            return format_unix_utc(secs);
        }
    }
    local_now().unwrap_or_else(|| {
        let secs = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        format_unix_utc(secs)
    })
}

/// Local wall-clock time with a numeric UTC offset, via `date`. Returns
/// `None` when `date` is unavailable or produces nothing (then the caller
/// falls back to UTC).
fn local_now() -> Option<String> {
    let output = Command::new("date")
        .arg("+%Y-%m-%dT%H:%M:%S%:z")
        .output()
        .ok()?;
    if !output.status.success() {
        return None;
    }
    let stamp = String::from_utf8(output.stdout).ok()?.trim().to_string();
    // Guard against a platform whose `date` lacks `%:z` (would echo the
    // literal back); only accept a real offset-suffixed timestamp.
    if stamp.contains("%:z") || stamp.is_empty() {
        return None;
    }
    Some(stamp)
}

fn format_unix_utc(secs: u64) -> String {
    let days = (secs / 86_400) as i64;
    let rem = secs % 86_400;
    let hour = rem / 3_600;
    let min = (rem % 3_600) / 60;
    let sec = rem % 60;
    let (year, month, day) = civil_from_days(days);
    format!("{year:04}-{month:02}-{day:02}T{hour:02}:{min:02}:{sec:02}Z")
}

/// Convert days since the Unix epoch (1970-01-01) into a `(year, month,
/// day)` civil date. Howard Hinnant's `civil_from_days` algorithm, valid
/// for the entire range we care about.
fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let year = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let month = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let year = if month <= 2 { year + 1 } else { year };
    (year, month, day)
}
