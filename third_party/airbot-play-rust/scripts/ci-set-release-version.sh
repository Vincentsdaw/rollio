#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
command -v python3 >/dev/null 2>&1 || {
    echo "ci-set-release-version.sh: python3 is required" >&2
    exit 127
}

exec python3 "$SCRIPT_DIR/ci_set_release_version.py" "$@"
