#!/usr/bin/env bash
# Diagnose Cora bridge participant initialization on a deployed robot.
#
# The script is read-only with respect to system configuration. It runs the
# bridge's bounded `selftest` twice: first with the normal environment, then
# with the three Cora SDK libraries preloaded from /opt/cora/lib. Comparing
# the results identifies the common SDK-library ordering / ABI problem.

set -uo pipefail

DEFAULT_BRIDGE="/usr/bin/rollio-cora-bridge"
DEFAULT_CORA_LIB_DIR="/opt/cora/lib"
DEFAULT_FRAMEWORK_CONFIG="/opt/robot_app/configs/framework_config.json"
DEFAULT_TOPIC="/robot/imu/head/data"

BRIDGE="${ROLLIO_CORA_BRIDGE_BIN:-$DEFAULT_BRIDGE}"
CORA_LIB_DIR="${ROLLIO_CORA_LIB_DIR:-$DEFAULT_CORA_LIB_DIR}"
FRAMEWORK_CONFIG="${ROLLIO_CORA_FRAMEWORK_CONFIG:-$DEFAULT_FRAMEWORK_CONFIG}"
DOMAIN_ID=""
TOPIC="$DEFAULT_TOPIC"
DISCOVER_SECS=6
RELAY_SECS=3
TRACE_LOADER=0
SKIP_DEFAULT=0
OUT_DIR=""

usage() {
    cat <<'EOF'
Usage: verify-cora-bridge.sh [options]

Runs read-only Cora bridge selftests and writes all evidence to an output
directory. Run it when Rollio is not collecting; it refuses to run alongside
an existing rollio-cora-bridge process.

Options:
  --domain-id N       DDS domain to test. Default: resolve from Rollio's
                      normal precedence (env, framework config, ROS env, 0).
  --topic TOPIC       A known continuously-published ROS topic for relay test.
                      Default: /robot/imu/head/data.
  --bridge PATH       Bridge wrapper to execute. Default: /usr/bin/rollio-cora-bridge.
  --cora-lib-dir DIR  Cora SDK library directory. Default: /opt/cora/lib.
  --output-dir DIR    Directory for logs. Default: /tmp/rollio-cora-bridge-verify-<timestamp>.
  --discover-secs N   DDS discovery duration passed to selftest. Default: 6.
  --relay-secs N      Relay sample duration passed to selftest. Default: 3.
  --trace-loader      Also capture a verbose LD_DEBUG=libs preload run.
  --skip-default      Run only the LD_PRELOAD case.
  -h, --help          Show this help.

The second test sets LD_PRELOAD for libcora_framework, libfastrtps, and
libfastcdr from the selected Cora SDK directory. No environment changes persist
after the script exits.
EOF
}

die() {
    printf 'verify-cora-bridge: %s\n' "$*" >&2
    exit 2
}

require_uint() {
    local name="$1"
    local value="$2"
    [[ "$value" =~ ^[0-9]+$ ]] || die "$name must be a non-negative integer, got: $value"
}

while (($# > 0)); do
    case "$1" in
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
        --bridge)
            (($# >= 2)) || die "--bridge requires a value"
            BRIDGE="$2"
            shift 2
            ;;
        --cora-lib-dir)
            (($# >= 2)) || die "--cora-lib-dir requires a value"
            CORA_LIB_DIR="$2"
            shift 2
            ;;
        --output-dir)
            (($# >= 2)) || die "--output-dir requires a value"
            OUT_DIR="$2"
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
        --trace-loader)
            TRACE_LOADER=1
            shift
            ;;
        --skip-default)
            SKIP_DEFAULT=1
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

require_uint "--discover-secs" "$DISCOVER_SECS"
require_uint "--relay-secs" "$RELAY_SECS"
if [[ -n "$DOMAIN_ID" ]]; then
    [[ "$DOMAIN_ID" =~ ^-?[0-9]+$ ]] || die "--domain-id must be an integer, got: $DOMAIN_ID"
fi

command -v timeout >/dev/null 2>&1 || die "missing required command: timeout"
command -v find >/dev/null 2>&1 || die "missing required command: find"
command -v sort >/dev/null 2>&1 || die "missing required command: sort"

if [[ ! -x "$BRIDGE" ]]; then
    if command -v "$BRIDGE" >/dev/null 2>&1; then
        BRIDGE="$(command -v "$BRIDGE")"
    else
        die "bridge is not executable: $BRIDGE"
    fi
fi

if pgrep -af '[r]ollio-cora-bridge' >/dev/null 2>&1; then
    printf 'A rollio-cora-bridge process is already running:\n' >&2
    pgrep -af '[r]ollio-cora-bridge' >&2 || true
    die "stop Rollio before running this diagnostic to avoid a second DDS participant"
fi

resolve_domain_from_framework_config() {
    [[ -r "$FRAMEWORK_CONFIG" ]] || return 1
    command -v python3 >/dev/null 2>&1 || return 1
    python3 - "$FRAMEWORK_CONFIG" <<'PY'
import json
import sys

try:
    with open(sys.argv[1], encoding="utf-8") as config_file:
        config = json.load(config_file)
    value = config.get("dds", {}).get("domain_id", config.get("domain_id"))
    if isinstance(value, int):
        print(value)
except (OSError, ValueError, TypeError):
    pass
PY
}

if [[ -z "$DOMAIN_ID" ]]; then
    if [[ "${ROLLIO_DDS_DOMAIN_ID:-}" =~ ^-?[0-9]+$ ]]; then
        DOMAIN_ID="$ROLLIO_DDS_DOMAIN_ID"
        DOMAIN_SOURCE="ROLLIO_DDS_DOMAIN_ID"
    else
        framework_domain="$(resolve_domain_from_framework_config || true)"
        if [[ "$framework_domain" =~ ^-?[0-9]+$ ]]; then
            DOMAIN_ID="$framework_domain"
            DOMAIN_SOURCE="$FRAMEWORK_CONFIG"
        elif [[ "${ROS_DOMAIN_ID:-}" =~ ^-?[0-9]+$ ]]; then
            DOMAIN_ID="$ROS_DOMAIN_ID"
            DOMAIN_SOURCE="ROS_DOMAIN_ID"
        else
            DOMAIN_ID=0
            DOMAIN_SOURCE="fallback"
        fi
    fi
else
    DOMAIN_SOURCE="--domain-id"
fi

if [[ -z "$OUT_DIR" ]]; then
    OUT_DIR="/tmp/rollio-cora-bridge-verify-$(date +%Y%m%d-%H%M%S)"
fi
mkdir -p "$OUT_DIR" || die "cannot create output directory: $OUT_DIR"

pick_library() {
    local stem="$1"
    find "$CORA_LIB_DIR" -maxdepth 1 -type f -name "${stem}.so.*" -print 2>/dev/null \
        | LC_ALL=C sort -V \
        | tail -n 1
}

CORA_FRAMEWORK="$(pick_library libcora_framework)"
FASTRTPS="$(pick_library libfastrtps)"
FASTCDR="$(pick_library libfastcdr)"

if [[ -z "$CORA_FRAMEWORK" || -z "$FASTRTPS" || -z "$FASTCDR" ]]; then
    cat >&2 <<EOF
verify-cora-bridge: required Cora SDK libraries were not found under $CORA_LIB_DIR
  libcora_framework: ${CORA_FRAMEWORK:-MISSING}
  libfastrtps:        ${FASTRTPS:-MISSING}
  libfastcdr:          ${FASTCDR:-MISSING}
EOF
    exit 2
fi

PRELOAD="$CORA_FRAMEWORK $FASTRTPS $FASTCDR"
TIMEOUT_SECS=$((DISCOVER_SECS + RELAY_SECS + 12))

real_bridge="$BRIDGE"
if [[ -x "/usr/libexec/rollio/$(basename "$BRIDGE")" ]]; then
    real_bridge="/usr/libexec/rollio/$(basename "$BRIDGE")"
fi

{
    printf 'bridge=%s\n' "$BRIDGE"
    printf 'real_bridge=%s\n' "$real_bridge"
    printf 'domain_id=%s\n' "$DOMAIN_ID"
    printf 'domain_source=%s\n' "$DOMAIN_SOURCE"
    printf 'topic=%s\n' "$TOPIC"
    printf 'framework_config=%s\n' "$FRAMEWORK_CONFIG"
    printf 'cora_lib_dir=%s\n' "$CORA_LIB_DIR"
    printf 'ld_preload=%s\n' "$PRELOAD"
    printf 'uname=%s\n' "$(uname -a)"
    printf 'ROLLIO_DDS_DOMAIN_ID=%s\n' "${ROLLIO_DDS_DOMAIN_ID:-}"
    printf 'ROS_DOMAIN_ID=%s\n' "${ROS_DOMAIN_ID:-}"
    printf 'LD_LIBRARY_PATH=%s\n' "${LD_LIBRARY_PATH:-}"
    printf 'existing_LD_PRELOAD=%s\n' "${LD_PRELOAD:-}"
} > "$OUT_DIR/environment.txt"

if command -v dpkg-query >/dev/null 2>&1; then
    dpkg-query -W -f='${binary:Package}\t${Version}\t${Architecture}\n' \
        rollio rollio-cora cora-sdk 2>&1 > "$OUT_DIR/packages.txt" || true
fi

if command -v ldd >/dev/null 2>&1; then
    LD_LIBRARY_PATH="$CORA_LIB_DIR:/opt/robot_app/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
        ldd "$real_bridge" > "$OUT_DIR/ldd.txt" 2>&1 || true
fi

printf 'Output directory: %s\n' "$OUT_DIR"
printf 'Bridge: %s\n' "$BRIDGE"
printf 'DDS domain: %s (%s)\n' "$DOMAIN_ID" "$DOMAIN_SOURCE"
printf 'Relay topic: %s\n' "$TOPIC"
printf 'Cora SDK preload: %s\n\n' "$PRELOAD"

default_status=999
preload_status=999

run_selftest() {
    local label="$1"
    shift
    local log="$OUT_DIR/${label}.log"

    printf '%s selftest...\n' "[$label] running"
    set +e
    env RUST_LOG=debug "$@" \
        timeout "${TIMEOUT_SECS}s" "$BRIDGE" selftest \
            --domain-id "$DOMAIN_ID" \
            --discover-secs "$DISCOVER_SECS" \
            --topic "$TOPIC" \
            --relay-secs "$RELAY_SECS" \
            2>&1 | tee "$log"
    local status=${PIPESTATUS[0]}
    set -e
    printf '[%s] exit status: %s (log: %s)\n\n' "$label" "$status" "$log"
    return "$status"
}

if ((SKIP_DEFAULT == 0)); then
    run_selftest default || default_status=$?
else
    printf '[default] skipped by --skip-default\n\n'
fi

run_selftest cora-preload "LD_PRELOAD=$PRELOAD" || preload_status=$?

if ((TRACE_LOADER == 1)); then
    loader_log="$OUT_DIR/cora-preload-loader.log"
    printf '[cora-preload-loader] capturing LD_DEBUG=libs output...\n'
    set +e
    env RUST_LOG=debug "LD_PRELOAD=$PRELOAD" LD_DEBUG=libs \
        timeout "${TIMEOUT_SECS}s" "$BRIDGE" selftest \
            --domain-id "$DOMAIN_ID" \
            --discover-secs "$DISCOVER_SECS" \
            --topic "$TOPIC" \
            --relay-secs "$RELAY_SECS" \
            > "$loader_log" 2>&1
    loader_status=$?
    set -e
    printf '[cora-preload-loader] exit status: %s (log: %s)\n\n' "$loader_status" "$loader_log"
fi

init_failed() {
    grep -Eq 'cora_bridge_create returned null|DDS participant init failed' "$1"
}

printf '%s\n' '--- Summary ---'
if ((SKIP_DEFAULT == 0)) && init_failed "$OUT_DIR/default.log" && ! init_failed "$OUT_DIR/cora-preload.log"; then
    printf '%s\n' 'Result: LD_PRELOAD bypassed the participant-init failure.'
    printf '%s\n' 'Likely cause: Cora/Fast-DDS library search order or ABI mismatch.'
elif init_failed "$OUT_DIR/cora-preload.log"; then
    printf '%s\n' 'Result: participant initialization still fails with Cora SDK libraries forced from /opt/cora/lib.'
    printf '%s\n' 'Likely scope: Cora SDK initialization, permissions/shared-memory resources, or robot runtime configuration.'
    printf '%s\n' 'The deployed bridge swallows the underlying C++ exception; retain this output for an instrumented bridge build.'
elif grep -q 'SELFTEST PASS' "$OUT_DIR/cora-preload.log"; then
    printf '%s\n' 'Result: Cora DDS initialization, discovery, and the selected relay topic passed with the forced Cora SDK libraries.'
else
    printf '%s\n' 'Result: the participant initialized, but the selftest did not complete.'
    printf '%s\n' 'Inspect the discovery count and relay error in cora-preload.log; verify the domain and --topic.'
fi

printf '%s\n' "Evidence saved in: $OUT_DIR"

if grep -q 'SELFTEST PASS' "$OUT_DIR/cora-preload.log"; then
    exit 0
fi
exit 1
