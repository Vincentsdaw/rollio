#!/usr/bin/env bash
# Install the AIRBOT Play CAN host payload vendored under debian/ into the
# same system paths used by the rollio .deb, then run the postinst configure
# hook (kernel modules + udev/systemd reload). Safe to re-run.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEBIAN_DIR="$ROOT/debian"

if [[ "${EUID:-$(id -u)}" -ne 0 ]]; then
    echo "setup-can-host: run as root (e.g. sudo ./build.py setup-can-host)" >&2
    exit 1
fi

for dir in bin lib/udev/rules.d lib/systemd/system DEBIAN; do
    if [[ ! -d "$DEBIAN_DIR/$dir" ]]; then
        echo "setup-can-host: missing $DEBIAN_DIR/$dir" >&2
        exit 1
    fi
done

missing=()
for cmd in slcand ip udevadm; do
    if ! command -v "$cmd" >/dev/null 2>&1; then
        missing+=("$cmd")
    fi
done
if ((${#missing[@]} > 0)); then
    echo "setup-can-host: warning: missing tools: ${missing[*]}" >&2
    echo "setup-can-host: install can-utils and iproute2 (the rollio .deb Depends on them)" >&2
fi

echo "setup-can-host: installing helper scripts to /usr/bin"
install -d /usr/bin
install -m 0755 "$DEBIAN_DIR/bin/"*.sh /usr/bin/
install -m 0755 "$DEBIAN_DIR/bin/bind_airbot_device" /usr/bin/

echo "setup-can-host: installing udev rules to /lib/udev/rules.d"
install -d /lib/udev/rules.d
install -m 0644 "$DEBIAN_DIR/lib/udev/rules.d/"*.rules /lib/udev/rules.d/

echo "setup-can-host: installing systemd units to /lib/systemd/system"
install -d /lib/systemd/system
install -m 0644 "$DEBIAN_DIR/lib/systemd/system/"*.service /lib/systemd/system/

echo "setup-can-host: running deb postinst configure hook"
sh "$DEBIAN_DIR/DEBIAN/postinst" configure

echo "setup-can-host: done (re-plug USB CAN adapters if can0 did not appear)"
