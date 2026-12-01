#!/usr/bin/env bash
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

patch --batch --dry-run -d third_party/pinocchio -p1 < patches/pinocchio-static-build.patch
patch --batch -d third_party/pinocchio -p1 < patches/pinocchio-static-build.patch
