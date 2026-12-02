"""Drive an AIRBOT Play arm with a single-joint sine via iceoryx2 joint_mit.

Publishes ``JointMitCommand15`` to ``{bus_root}/arm/commands/joint_mit`` so the
arm tracks a smooth sine on one joint (default joint[0]) while every other joint
is held at 0. Requires ``rollio-device-airbot-play`` already running.

Prerequisites:

  # Terminal 1 - start the device (set interface/id in the TOML first)
  rollio-device-airbot-play run --config config/cmd-cora-airbot-g2t.toml

  # Terminal 2 - this script (bus_root must match the config)
  uv run python robots/airbot_play_rust/scripts/airbot_joint_sine.py \\
      --bus-root airbot_play

  # Install the matching iceoryx2 wheel once if needed:
  uv pip install dist/iceoryx2-*.whl

Smoothness notes:

  * The AIRBOT driver consumes ONLY the ``position`` field of joint_mit and
    re-submits it as a direct joint target; the per-joint ``kp``/``kd`` carried
    in the message are ignored. Motor gains come from the arm channel's
    ``[devices.channels.command_defaults]`` ``joint_mit_kp``/``joint_mit_kd``
    (driver defaults when omitted). Smoothness therefore comes from a clean,
    high-rate, jump-free position trajectory -- which is what this script emits.
  * The trajectory blends out of the live measured pose with a smoothstep ramp
    so there is no step at t=0, then again on exit so the arm stops cleanly.
"""

from __future__ import annotations

import argparse
import contextlib
import ctypes
import math
import time
from typing import Any, ClassVar

import iceoryx2

ARM_DOF = 6
MAX_DOF = 15


# --- message + enum mirrors (rollio_types::messages / DeviceChannelMode) ------
class DeviceChannelMode(ctypes.c_int):
    DISABLED = 0
    ENABLED = 1
    FREE_DRIVE = 2
    COMMAND_FOLLOWING = 3
    IDENTIFYING = 4

    @staticmethod
    def type_name() -> str:
        return "DeviceChannelMode"


class JointVector15(ctypes.Structure):
    _fields_: ClassVar = [
        ("timestamp_us", ctypes.c_uint64),
        ("len", ctypes.c_uint32),
        ("values", ctypes.c_double * MAX_DOF),
    ]

    @staticmethod
    def type_name() -> str:
        return "JointVector15"


class JointMitCommand15(ctypes.Structure):
    _fields_: ClassVar = [
        ("timestamp_us", ctypes.c_uint64),
        ("len", ctypes.c_uint32),
        ("position", ctypes.c_double * MAX_DOF),
        ("velocity", ctypes.c_double * MAX_DOF),
        ("effort", ctypes.c_double * MAX_DOF),
        ("kp", ctypes.c_double * MAX_DOF),
        ("kd", ctypes.c_double * MAX_DOF),
    ]

    @staticmethod
    def type_name() -> str:
        return "JointMitCommand15"


def mode_label(value: int | None) -> str:
    return {
        DeviceChannelMode.DISABLED: "disabled",
        DeviceChannelMode.ENABLED: "enabled",
        DeviceChannelMode.FREE_DRIVE: "free-drive",
        DeviceChannelMode.COMMAND_FOLLOWING: "command-following",
        DeviceChannelMode.IDENTIFYING: "identifying",
        None: "unknown",
    }.get(value, f"unknown({value})")


def channel_mode_control_service(bus_root: str, channel_type: str) -> str:
    return f"{bus_root}/{channel_type}/control/mode"


def channel_mode_info_service(bus_root: str, channel_type: str) -> str:
    return f"{bus_root}/{channel_type}/info/mode"


def channel_command_service(bus_root: str, channel_type: str, command_kind: str) -> str:
    return f"{bus_root}/{channel_type}/commands/{command_kind}"


def channel_state_service(bus_root: str, channel_type: str, state_kind: str) -> str:
    return f"{bus_root}/{channel_type}/states/{state_kind}"


def smoothstep(x: float) -> float:
    """C1-continuous 0->1 ramp (zero slope at both ends)."""
    x = max(0.0, min(1.0, x))
    return x * x * (3.0 - 2.0 * x)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="AIRBOT Play single-joint sine via joint_mit")
    p.add_argument("--bus-root", default="airbot_play", help="Device bus_root (def: airbot_play)")
    p.add_argument("--channel", default="arm", help="Arm channel type (default: arm)")
    p.add_argument("--joint", type=int, default=0, help="Joint index to oscillate (default: 0)")
    p.add_argument("--amplitude", type=float, default=0.3, help="Sine amplitude, rad (def: 0.3)")
    p.add_argument("--freq", type=float, default=0.25, help="Sine frequency, Hz (default: 0.25)")
    p.add_argument("--center", type=float, default=0.0, help="Sine center, rad (default: 0.0)")
    p.add_argument(
        "--center-at-current",
        action="store_true",
        help="Center the sine at the joint's current measured position instead of --center.",
    )
    p.add_argument("--rate", type=float, default=250.0, help="Publish rate, Hz (default: 250)")
    p.add_argument("--ramp", type=float, default=2.0, help="Smoothstep ramp in/out, s (def: 2.0)")
    p.add_argument("--duration", type=float, default=0.0, help="Run seconds; 0 = until Ctrl-C")
    p.add_argument("--countdown", type=float, default=2.0, help="Abort window before engaging, s")
    p.add_argument(
        "--on-exit",
        choices=("hold", "free-drive", "disable"),
        default="hold",
        help="Channel mode after stopping (default: hold = stay command-following at rest).",
    )
    return p.parse_args()


def open_service(iox2: Any, node: Any, name: str, payload_type: Any):
    return node.service_builder(iox2.ServiceName.new(name)).publish_subscribe(payload_type).open()


def wait_for_positions(subscriber: Any, node: Any, timeout_s: float) -> list[float] | None:
    """Block until one joint_position sample arrives, returning the first ARM_DOF values."""
    deadline = time.monotonic() + timeout_s
    period = iceoryx2.Duration.from_millis(20)
    latest: list[float] | None = None
    while time.monotonic() < deadline:
        while True:
            sample = subscriber.receive()
            if sample is None:
                break
            payload = sample.payload().contents
            n = min(int(payload.len), ARM_DOF)
            latest = [float(payload.values[i]) for i in range(n)]
            latest += [0.0] * (ARM_DOF - len(latest))
        if latest is not None:
            return latest
        try:
            node.wait(period)
        except iceoryx2.NodeWaitFailure:
            return latest
    return latest


def drain_positions(subscriber: Any) -> list[float] | None:
    latest: list[float] | None = None
    while True:
        sample = subscriber.receive()
        if sample is None:
            return latest
        payload = sample.payload().contents
        n = min(int(payload.len), ARM_DOF)
        vals = [float(payload.values[i]) for i in range(n)]
        latest = vals + [0.0] * (ARM_DOF - len(vals))


def drain_mode(subscriber: Any) -> int | None:
    latest: int | None = None
    while True:
        sample = subscriber.receive()
        if sample is None:
            return latest
        latest = int(sample.payload().contents.value)


def send_mode(publisher: Any, value: int) -> None:
    publisher.send_copy(DeviceChannelMode(value))


def send_positions(publisher: Any, positions: list[float]) -> None:
    cmd = JointMitCommand15()
    cmd.timestamp_us = int(time.time() * 1_000_000)
    cmd.len = ARM_DOF
    for i in range(ARM_DOF):
        cmd.position[i] = positions[i]
        # velocity/effort/kp/kd intentionally left 0: the AIRBOT driver ignores
        # them for joint_mit and applies its own FOLLOWING_KP/FOLLOWING_KD gains.
    publisher.send_copy(cmd)


def main() -> int:
    args = parse_args()
    if not (0 <= args.joint < ARM_DOF):
        raise SystemExit(f"--joint must be in [0, {ARM_DOF - 1}]")
    if args.rate <= 0:
        raise SystemExit("--rate must be > 0")

    iceoryx2.set_log_level_from_env_or(iceoryx2.LogLevel.Warn)
    node = iceoryx2.NodeBuilder.new().create(iceoryx2.ServiceType.Ipc)

    bus, ch = args.bus_root, args.channel
    try:
        mode_ctrl = open_service(
            iceoryx2, node, channel_mode_control_service(bus, ch), DeviceChannelMode
        )
        mode_info = open_service(
            iceoryx2, node, channel_mode_info_service(bus, ch), DeviceChannelMode
        )
        cmd_svc = open_service(
            iceoryx2, node, channel_command_service(bus, ch, "joint_mit"), JointMitCommand15
        )
        state_svc = open_service(
            iceoryx2, node, channel_state_service(bus, ch, "joint_position"), JointVector15
        )
    except Exception as exc:
        raise SystemExit(
            f"failed to open services on bus_root={bus!r} channel={ch!r}: {exc}\n"
            "Is `rollio-device-airbot-play` running with a matching arm channel?"
        ) from exc

    mode_pub = mode_ctrl.publisher_builder().create()
    mode_sub = mode_info.subscriber_builder().create()
    cmd_pub = cmd_svc.publisher_builder().create()
    state_sub = state_svc.subscriber_builder().create()

    state_name = channel_state_service(bus, ch, "joint_position")
    print(f"Waiting for joint_position feedback on {state_name} ...")
    q_start = wait_for_positions(state_sub, node, timeout_s=3.0)
    if q_start is None:
        raise SystemExit("no joint_position feedback - is the device publishing arm state?")

    center = q_start[args.joint] if args.center_at_current else args.center
    rest = [0.0] * ARM_DOF
    rest[args.joint] = center

    start_str = ", ".join(f"{v:+.3f}" for v in q_start)
    rest_str = ", ".join(f"{v:+.3f}" for v in rest)
    peak_deg = math.degrees(args.amplitude)
    print("Plan:")
    print(f"  start q  : [{start_str}] rad")
    print(f"  rest q   : [{rest_str}] rad  (joints != {args.joint} -> 0)")
    print(
        f"  sine     : joint[{args.joint}] = {center:+.3f} + "
        f"{args.amplitude:.3f}*sin(2pi*{args.freq:.3f}*t) rad  (peak +/-{peak_deg:.1f} deg)"
    )
    print(f"  rate/ramp: {args.rate:.0f} Hz, smoothstep {args.ramp:.2f}s in/out")
    print(f"  on exit  : {args.on_exit}")
    if args.countdown > 0:
        print(f"Engaging command-following in {args.countdown:.1f}s - Ctrl-C now to abort.")
        try:
            time.sleep(args.countdown)
        except KeyboardInterrupt:
            print("\naborted before engaging; no mode change sent.")
            return 0

    period = iceoryx2.Duration.from_millis(max(int(1000.0 / args.rate), 1))
    send_mode(mode_pub, DeviceChannelMode.COMMAND_FOLLOWING)

    two_pi_f = 2.0 * math.pi * args.freq
    last_cmd = list(q_start)
    reported_mode: int | None = None
    measured = list(q_start)
    last_status = 0.0

    def status_line(phase: str, t: float) -> None:
        nonlocal last_status
        now = time.monotonic()
        if now - last_status < 0.5:
            return
        last_status = now
        print(
            f"\r[{phase}] t={t:6.2f}s mode={mode_label(reported_mode):17s} "
            f"cmd[{args.joint}]={last_cmd[args.joint]:+.3f} "
            f"meas[{args.joint}]={measured[args.joint]:+.3f} rad   ",
            end="",
            flush=True,
        )

    start = time.monotonic()
    try:
        while True:
            t = time.monotonic() - start
            if args.duration > 0 and t >= args.duration:
                break
            blend = smoothstep(t / args.ramp) if args.ramp > 0 else 1.0
            desired = [0.0] * ARM_DOF
            desired[args.joint] = center + args.amplitude * math.sin(two_pi_f * t)
            cmd = [q_start[i] + blend * (desired[i] - q_start[i]) for i in range(ARM_DOF)]
            send_positions(cmd_pub, cmd)
            last_cmd = cmd

            m = drain_positions(state_sub)
            if m is not None:
                measured = m
            rm = drain_mode(mode_sub)
            if rm is not None:
                reported_mode = rm
            status_line("run", t)
            try:
                node.wait(period)
            except iceoryx2.NodeWaitFailure:
                break
    except KeyboardInterrupt:
        print("\nstopping (Ctrl-C) - ramping to rest ...")

    # Smooth ramp-out: blend from the last command to the rest pose.
    if args.ramp > 0:
        out_start = time.monotonic()
        ramp_from = list(last_cmd)
        while True:
            tau = time.monotonic() - out_start
            fac = smoothstep(tau / args.ramp)
            cmd = [ramp_from[i] + fac * (rest[i] - ramp_from[i]) for i in range(ARM_DOF)]
            send_positions(cmd_pub, cmd)
            last_cmd = cmd
            m = drain_positions(state_sub)
            if m is not None:
                measured = m
            status_line("ramp-out", tau)
            if tau >= args.ramp:
                break
            try:
                node.wait(period)
            except iceoryx2.NodeWaitFailure:
                break
    else:
        send_positions(cmd_pub, rest)
        last_cmd = list(rest)

    print()
    if args.on_exit == "free-drive":
        send_mode(mode_pub, DeviceChannelMode.FREE_DRIVE)
        print("channel set to free-drive (compliant).")
    elif args.on_exit == "disable":
        send_mode(mode_pub, DeviceChannelMode.DISABLED)
        print("channel set to disabled.")
    else:
        print("holding last target in command-following.")
    # Give iceoryx2 a moment to flush the final mode/command before exit.
    with contextlib.suppress(iceoryx2.NodeWaitFailure):
        node.wait(iceoryx2.Duration.from_millis(50))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
