#!/usr/bin/env bash
# Repair the deployed Rollio Cora bridge runtime without replacing its ELF.
#
# The Cora SDK owns /opt/cora.  This script only replaces the bridge wrapper,
# keeps a timestamped backup, and optionally runs the bridge selftest through
# the repaired entry point.

set -Eeuo pipefail

DEFAULT_BRIDGE="/usr/bin/rollio-cora-bridge"
DEFAULT_REAL_BRIDGE="/usr/libexec/rollio/rollio-cora-bridge"
DEFAULT_CORA_LIB_DIR="/opt/cora/lib"
DEFAULT_BACKUP_DIR="/var/backups/rollio-cora-runtime"
DEFAULT_TOPIC="/robot/imu/head/data"

BRIDGE="${ROLLIO_CORA_BRIDGE_BIN:-$DEFAULT_BRIDGE}"
REAL_BRIDGE="${ROLLIO_CORA_BRIDGE_REAL_BIN:-$DEFAULT_REAL_BRIDGE}"
CORA_LIB_DIR="${ROLLIO_CORA_LIB_DIR:-$DEFAULT_CORA_LIB_DIR}"
BACKUP_DIR="${ROLLIO_CORA_BACKUP_DIR:-$DEFAULT_BACKUP_DIR}"
DOMAIN_ID=""
TOPIC="$DEFAULT_TOPIC"
SKIP_SELFTEST=0
DISCOVER_SECS=6
RELAY_SECS=3

usage() {
    cat <<'EOF'
Usage: fix-cora-sdk-runtime.sh [options]

Backs up /usr/bin/rollio-cora-bridge and installs a wrapper that loads the
Cora SDK stable symlinks from /opt/cora/lib before any inherited ROS or
robot-app libraries.
The real ELF remains at /usr/libexec/rollio/rollio-cora-bridge.

Options:
  --bridge PATH       Wrapper to replace. Default: /usr/bin/rollio-cora-bridge.
  --real-bridge PATH  Real bridge ELF. Default: /usr/libexec/rollio/rollio-cora-bridge.
  --cora-lib-dir DIR  Cora SDK libraries. Default: /opt/cora/lib.
  --backup-dir DIR    Backup directory. Default: /var/backups/rollio-cora-runtime.
  --domain-id N       DDS domain for the optional selftest.
  --topic TOPIC       Relay topic for the optional selftest.
  --discover-secs N   Discovery seconds for the optional selftest. Default: 6.
  --relay-secs N      Relay seconds for the optional selftest. Default: 3.
  --skip-selftest     Install the wrapper without starting a participant.
  -h, --help          Show this help.

The script refuses to run while a rollio-cora-bridge process is active. The
original wrapper is recoverable from the printed backup path.
EOF
}

die() {
    printf 'fix-cora-sdk-runtime: %s\n' "$*" >&2
    exit 2
}

require_uint() {
    local name="$1"
    local value="$2"
    [[ "$value" =~ ^[0-9]+$ ]] || die "$name must be a non-negative integer, got: $value"
}

while (($# > 0)); do
    case "$1" in
        --bridge)
            (($# >= 2)) || die "--bridge requires a value"
            BRIDGE="$2"
            shift 2
            ;;
        --real-bridge)
            (($# >= 2)) || die "--real-bridge requires a value"
            REAL_BRIDGE="$2"
            shift 2
            ;;
        --cora-lib-dir)
            (($# >= 2)) || die "--cora-lib-dir requires a value"
            CORA_LIB_DIR="$2"
            shift 2
            ;;
        --backup-dir)
            (($# >= 2)) || die "--backup-dir requires a value"
            BACKUP_DIR="$2"
            shift 2
            ;;
        --domain-id)
            (($# >= 2)) || die "--domain-id requires a value"
            DOMAIN_ID="$2"
            shift 2
            ;;
        --topic)
            (($# >= 2)) || die "--topic requires a value"
            TOPIC="$2"
            shift 2
            ;;
        --discover-secs)
            (($# >= 2)) || die "--discover-secs requires a value"
            DISCOVER_SECS="$2"
            shift 2
            ;;
        --relay-secs)
            (($# >= 2)) || die "--relay-secs requires a value"
            RELAY_SECS="$2"
            shift 2
            ;;
        --skip-selftest)
            SKIP_SELFTEST=1
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            die "unknown option: $1"
            ;;
    esac
done

(( EUID == 0 )) || die "run as root so the system wrapper can be backed up and replaced"
command -v pgrep >/dev/null 2>&1 || die "missing required command: pgrep"
require_uint "--discover-secs" "$DISCOVER_SECS"
require_uint "--relay-secs" "$RELAY_SECS"
if [[ -n "$DOMAIN_ID" ]]; then
    [[ "$DOMAIN_ID" =~ ^-?[0-9]+$ ]] || die "--domain-id must be an integer, got: $DOMAIN_ID"
fi

if pgrep -af '[r]ollio-cora-bridge' >/dev/null 2>&1; then
    pgrep -af '[r]ollio-cora-bridge' >&2 || true
    die "stop Rollio and the Cora bridge before changing its wrapper"
fi

[[ -f "$BRIDGE" ]] || die "bridge wrapper does not exist: $BRIDGE"
[[ "$BRIDGE" != "$REAL_BRIDGE" ]] || die "--bridge and --real-bridge must be different paths"
[[ -x "$REAL_BRIDGE" ]] || die "real bridge ELF is not executable: $REAL_BRIDGE"
[[ -d "$CORA_LIB_DIR" ]] || die "Cora SDK library directory does not exist: $CORA_LIB_DIR"

pick_library() {
    local stem="$1"
    printf '%s\n' "$CORA_LIB_DIR/${stem}.so"
}

declare -a CORA_LIBS=()
for stem in libcora_framework libfastrtps libfastcdr; do
    selected="$(pick_library "$stem")"
    [[ -n "$selected" && -f "$selected" ]] || \
        die "missing $stem.so* under $CORA_LIB_DIR"
    CORA_LIBS+=("$selected")
done

install -d -m 0755 "$BACKUP_DIR"
stamp="$(date +%Y%m%d-%H%M%S)-$$"
backup="$BACKUP_DIR/$(basename "$BRIDGE").$stamp.bak"
cp -a -- "$BRIDGE" "$backup"

tmp_wrapper="$(mktemp "${BRIDGE}.new.XXXXXX")"
cleanup() {
    rm -f -- "$tmp_wrapper"
}
trap cleanup EXIT

cat > "$tmp_wrapper" <<EOF
#!/bin/sh
# Installed by fix-cora-sdk-runtime.sh. The SDK is supplied by cora-sdk.
set -eu

CORA_LIB_DIR="$CORA_LIB_DIR"
REAL_BRIDGE="$REAL_BRIDGE"

pick_library() {
    stem="\$1"
    printf '%s\\n' "\$CORA_LIB_DIR/\${stem}.so"
}

CORA_PRELOAD=""
for stem in libcora_framework libfastrtps libfastcdr; do
    library="\$(pick_library "\$stem")"
    if [ -z "\$library" ] || [ ! -f "\$library" ]; then
        printf '%s\\n' "rollio-cora-bridge: missing \$stem.so* under \$CORA_LIB_DIR" >&2
        exit 127
    fi
    if [ -n "\$CORA_PRELOAD" ]; then
        CORA_PRELOAD="\$CORA_PRELOAD:\$library"
    else
        CORA_PRELOAD="\$library"
    fi
done

LD_LIBRARY_PATH="\$CORA_LIB_DIR:/opt/robot_app/lib\${LD_LIBRARY_PATH:+:\$LD_LIBRARY_PATH}"
if [ -n "\${LD_PRELOAD:-}" ]; then
    LD_PRELOAD="\$CORA_PRELOAD:\$LD_PRELOAD"
else
    LD_PRELOAD="\$CORA_PRELOAD"
fi
export LD_LIBRARY_PATH LD_PRELOAD
exec "\$REAL_BRIDGE" "\$@"
EOF
chmod 0755 "$tmp_wrapper"
chown --reference="$BRIDGE" "$tmp_wrapper" 2>/dev/null || true
mv -f -- "$tmp_wrapper" "$BRIDGE"
trap - EXIT

printf '[ok] installed Cora SDK wrapper: %s\n' "$BRIDGE"
printf '[ok] original wrapper backup: %s\n' "$backup"
printf '[ok] preload libraries: %s\n' "${CORA_LIBS[*]}"

if (( SKIP_SELFTEST == 1 )); then
    printf '[skip] selftest disabled\n'
    exit 0
fi

command -v timeout >/dev/null 2>&1 || die "missing required command: timeout"
timeout_secs=$((DISCOVER_SECS + RELAY_SECS + 12))
declare -a selftest_args=(selftest --discover-secs "$DISCOVER_SECS" --topic "$TOPIC" --relay-secs "$RELAY_SECS")
if [[ -n "$DOMAIN_ID" ]]; then
    selftest_args+=(--domain-id "$DOMAIN_ID")
fi

printf '[run] bridge selftest (timeout %ss)\n' "$timeout_secs"
set +e
RUST_LOG=debug timeout "${timeout_secs}s" "$BRIDGE" "${selftest_args[@]}"
status=$?
set -e
if (( status != 0 )); then
    printf '[error] selftest failed with status %s; wrapper backup remains at %s\n' \
        "$status" "$backup" >&2
    exit "$status"
fi
printf '[ok] Cora bridge selftest passed\n'
