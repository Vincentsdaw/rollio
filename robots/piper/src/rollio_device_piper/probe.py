"""SocketCAN discovery and passive feedback validation. No motor commands."""

import contextlib
import sys
import time
from dataclasses import dataclass
from pathlib import Path

from .backend import read_gripper_feedback, read_joint_feedback

DEFAULT_PROBE_TIMEOUT_MS = 350
SYS_CLASS_NET = Path("/sys/class/net")


@dataclass(frozen=True, slots=True)
class ValidationResult:
    valid: bool
    observed_channels: tuple[str, ...]
    reason: str


def list_can_interfaces() -> list[str]:
    """Enumerate ARPHRD_CAN interfaces, including renamed interfaces."""
    interfaces = []
    if not SYS_CLASS_NET.is_dir():
        return interfaces
    for entry in sorted(SYS_CLASS_NET.iterdir()):
        try:
            if int((entry / "type").read_text().strip()) == 280:
                interfaces.append(entry.name)
        except (OSError, ValueError):
            continue
    return interfaces


def validate_device(
    interface: str,
    channel_types: tuple[str, ...] = ("arm", "gripper"),
    timeout_ms: int = DEFAULT_PROBE_TIMEOUT_MS,
) -> ValidationResult:
    """Observe fresh feedback for all requested channels within one wait budget.

    This checks PiPER-compatible feedback, not a unique product identity.
    The interface must already be UP; validation never changes CAN settings.
    """
    requested = set(channel_types)
    if not requested or not requested <= {"arm", "gripper"}:
        return ValidationResult(False, (), "channel types must be arm and/or gripper")
    if timeout_ms <= 0:
        raise ValueError("timeout_ms must be positive")
    if interface not in list_can_interfaces():
        return ValidationResult(False, (), "CAN interface not found")
    try:
        flags = int((SYS_CLASS_NET / interface / "flags").read_text().strip(), 16)
    except (OSError, ValueError):
        return ValidationResult(False, (), "cannot read CAN interface flags")
    if not flags & 1:
        return ValidationResult(False, (), "CAN interface is DOWN; activate it first")

    observed = set()
    piper = None
    try:
        # Protect controller's JSON stdout even if the SDK prints diagnostics.
        with contextlib.redirect_stdout(sys.stderr):
            from piper_sdk import C_PiperInterface_V3

            piper = C_PiperInterface_V3(interface)
            piper.ConnectPort(piper_init=False)
            deadline = time.monotonic() + timeout_ms / 1000
            while time.monotonic() < deadline:
                for name, reader in [
                    ("arm", read_joint_feedback),
                    ("gripper", read_gripper_feedback),
                ]:
                    if name in requested and reader(piper) is not None:
                        observed.add(name)
                if requested <= observed:
                    return ValidationResult(
                        True, tuple(sorted(observed)), "fresh feedback observed"
                    )
                time.sleep(min(0.005, max(0, deadline - time.monotonic())))
        missing = ", ".join(sorted(requested - observed))
        return ValidationResult(False, tuple(sorted(observed)), f"no fresh feedback for: {missing}")
    except Exception as exc:
        return ValidationResult(False, tuple(sorted(observed)), f"{type(exc).__name__}: {exc}")
    finally:
        if piper is not None:
            try:
                with contextlib.redirect_stdout(sys.stderr):
                    piper.DisconnectPort()
            except Exception as exc:
                print(f"PiPER validation cleanup: {exc}", file=sys.stderr)


def probe_devices(timeout_ms: int = DEFAULT_PROBE_TIMEOUT_MS) -> list[dict]:
    """Return confirmed arm feedback sources using a shared discovery budget."""
    if timeout_ms <= 0:
        raise ValueError("timeout_ms must be positive")
    deadline = time.monotonic() + timeout_ms / 1000
    devices = []
    interfaces = list_can_interfaces()
    for index, interface in enumerate(interfaces):
        remaining_ms = int((deadline - time.monotonic()) * 1000)
        if remaining_ms <= 0:
            break
        # A silent first bus must not consume the whole budget for later buses.
        share_ms = max(1, remaining_ms // (len(interfaces) - index))
        result = validate_device(interface, ("arm",), share_ms)
        if result.valid:
            devices.append({"id": interface, "interface": interface, "transport": "can"})
    return devices
