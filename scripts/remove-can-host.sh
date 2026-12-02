#!/usr/bin/env bash
# Remove the AIRBOT Play CAN host payload installed by setup-can-host.sh
# (or the rollio .deb), revert bind_airbot_device artifacts, stop slcan
# units, and run the deb postrm purge hook (udev/systemd reload).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEBIAN_DIR="$ROOT/debian"

if [[ "${EUID:-$(id -u)}" -ne 0 ]]; then
    echo "remove-can-host: run as root (e.g. sudo ./build.py remove-can-host)" >&2
    exit 1
fi

stop_matching_units() {
    local pattern="$1"
    local unit

    while IFS= read -r unit; do
        [[ -n "$unit" ]] || continue
        echo "remove-can-host: stopping $unit"
        systemctl stop "$unit" 2>/dev/null || true
        systemctl disable "$unit" 2>/dev/null || true
    done < <(systemctl list-units "$pattern" --all --no-legend --plain 2>/dev/null | awk '{print $1}')
}

if command -v systemctl >/dev/null 2>&1; then
    stop_matching_units 'slcan@*.service'
    stop_matching_units 'slcan_*@*.service'
fi

echo "remove-can-host: removing vendored helper scripts from /usr/bin"
rm -f \
    /usr/bin/slcan_add.sh \
    /usr/bin/can_add.sh \
    /usr/bin/bind_airbot_device

echo "remove-can-host: removing vendored udev rules from /lib/udev/rules.d"
rm -f \
    /lib/udev/rules.d/90-usb-slcan.rules \
    /lib/udev/rules.d/90-usb-can.rules

echo "remove-can-host: removing vendored systemd unit from /lib/systemd/system"
rm -f /lib/systemd/system/slcan@.service

echo "remove-can-host: removing bind_airbot_device artifacts"
rm -f /etc/udev/rules.d/91-usb-can-airbot.rules
rm -f /etc/udev/rules.d/91-usb-slcan-airbot.rules
rm -f /etc/udev/rules.d/*airbot*.rules

for unit in /etc/systemd/system/slcan_*@.service; do
    [[ -e "$unit" ]] || continue
    echo "remove-can-host: removing $(basename "$unit")"
    rm -f "$unit"
done

rm -f /usr/local/bin/slcan_add_*.sh

echo "remove-can-host: running deb postrm purge hook"
sh "$DEBIAN_DIR/DEBIAN/postrm" purge

echo "remove-can-host: done (CAN interfaces may remain up until unplugged or ip link set down)"
