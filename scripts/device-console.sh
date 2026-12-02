#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
if [[ " $* " == *" --open "* ]]; then
  mkdir -p "$ROOT/rollio-logs/device-console"
  exec >> "$ROOT/rollio-logs/device-console/launcher.log" 2>&1
fi
source "$ROOT/config/local/rollio-runtime-env.sh"
exec "$VIRTUAL_ENV/bin/python" "$ROOT/scripts/device_console.py" "$@"
