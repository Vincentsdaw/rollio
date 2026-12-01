//! Compile-time build metadata shared by every rollio binary.
//!
//! Wire these into a clap CLI so `--version` / `-V` report the build
//! version, profile, and timestamp:
//!
//! ```ignore
//! #[derive(clap::Parser)]
//! #[command(
//!     version = rollio_build_info::VERSION,
//!     long_version = rollio_build_info::LONG_VERSION,
//! )]
//! struct Cli { /* ... */ }
//! ```
//!
//! `-V` prints [`VERSION`] (the bare semver); `--version` prints
//! [`LONG_VERSION`] (semver + build type + build time).
//!
//! [`VERSION`] is derived from git tags at build time (setuptools_scm-style)
//! by this crate's `build.rs` -- `1.2.0` on a release tag, `1.2.0-dev.N+g<sha>`
//! off-tag. The same rule lives in `buildlib/version.py`, so `build.py` and a
//! bare `cargo build` report identical versions. `[package] version` in
//! `Cargo.toml` is only a static placeholder and is no longer stamped.

/// Semantic version of the build (e.g. `1.2.0`). Git-tag-derived by `build.rs`
/// (injectable via the `ROLLIO_VERSION` env var from `build.py`).
pub const VERSION: &str = env!("ROLLIO_VERSION");

/// Cargo build profile: `debug`, `release`, or `unknown`.
pub const BUILD_PROFILE: &str = env!("ROLLIO_BUILD_PROFILE");

/// ISO-8601 timestamp of the build. Defaults to the build host's local
/// time with a numeric offset (e.g. `2026-06-03T12:34:56+08:00`); an
/// injected `ROLLIO_BUILD_TIME` is used verbatim and a `SOURCE_DATE_EPOCH`
/// derived stamp stays in UTC (`...Z`).
pub const BUILD_TIME: &str = env!("ROLLIO_BUILD_TIME");

/// Multi-line version string shown by clap's `--version`.
pub const LONG_VERSION: &str = concat!(
    env!("ROLLIO_VERSION"),
    "\nbuild type: ",
    env!("ROLLIO_BUILD_PROFILE"),
    "\nbuild time: ",
    env!("ROLLIO_BUILD_TIME"),
);
