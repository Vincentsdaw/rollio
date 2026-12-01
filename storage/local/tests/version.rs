//! Smoke test for the shared `rollio-build-info` `--version` wiring.
//!
//! `rollio-storage-local` is a cheap-to-build binary that opts into the
//! shared `version` / `long_version` clap attributes, so it stands in for
//! every rollio binary: if the wiring regresses (missing dependency, wrong
//! const, clap attribute dropped) this fails fast.

use std::process::Command;

const BIN: &str = env!("CARGO_BIN_EXE_rollio-storage-local");

#[test]
fn long_version_reports_build_metadata() {
    let output = Command::new(BIN)
        .arg("--version")
        .output()
        .expect("failed to run --version");
    assert!(output.status.success(), "--version should exit 0");

    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.starts_with("rollio-storage-local "),
        "expected program + version on the first line, got: {stdout:?}"
    );
    assert!(
        stdout.contains("build type:"),
        "expected a build type line, got: {stdout:?}"
    );
    assert!(
        stdout.contains("build time:"),
        "expected a build time line, got: {stdout:?}"
    );
}

#[test]
fn short_version_is_terse() {
    let output = Command::new(BIN)
        .arg("-V")
        .output()
        .expect("failed to run -V");
    assert!(output.status.success(), "-V should exit 0");

    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.starts_with("rollio-storage-local "),
        "expected program + version on the first line, got: {stdout:?}"
    );
    assert!(
        !stdout.contains("build type:"),
        "-V should print only the bare version, got: {stdout:?}"
    );
}
