#!/usr/bin/env bash
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

scripts/ci-apply-pinocchio-patch.sh
cargo install --locked cargo-deb
cargo build --locked --release --bins
cargo deb --locked --no-build --verbose
