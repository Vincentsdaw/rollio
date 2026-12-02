"""Emulate the cmd device's bus output to isolate teleop vs websocket jerk.

This is the companion to ``airbot_joint_sine.py``. Where that script talks
*directly* to the arm's ``commands/joint_mit`` topic (bypassing both the cmd
device and the teleop-router), this script publishes the **leader joint state**
that ``rollio-device-cmd`` would publish when it receives a websocket action:

    JointVector15 -> policy_cmd/joint/states/joint_position

So the command path under test is:

    this script  ->  policy_cmd/joint/states/joint_position
                 ->  teleop-router (ruckig smoothing + direct-joint mapping)
                 ->  airbot_play/arm/commands/joint_position
                 ->  arm

i.e. identical to a real teleop run except the websocket hop and the cmd
device are shortcut. Interpretation:

  * If motion here is ALSO smooth -> the jerk lives in the websocket / cmd
    device path (serialization, network, action cadence).
  * If motion here is jerky -> the jerk lives in the teleop-router (ruckig
    retiming, low leader cadence, mapping) and not the websocket.

The sine trajectory + defaults match ``airbot_joint_sine.py`` so the motion is
directly comparable.

Prerequisites:

  # Terminal 1 - full stack (spawns cmd device + teleop-router + arm device).
  # The arm boots in command-following per the config, so no mode setup needed.
  rollio collect -c config.toml

  #   Do NOT also connect a websocket policy client: that would make two
  #   leaders publishing onto the same topic.

  # Terminal 2 - this script
  uv run python robots/airbot_play_rust/scripts/airbot_teleop_sine.py

  # Install the matching iceoryx2 wheel once if needed:
  uv pip install dist/iceoryx2-*.whl

Note: unlike airbot_joint_sine.py this script intentionally does NO client-side
ramp/smoothing -- the cmd device forwards raw targets and the teleop-router's
ruckig smoother is what we are exercising. The initial approach is jerk-limited
by ruckig (seeded from the follower's live state), so a center far from the
arm's current pose is handled safely by the router.
"""

from __future__ import annotations

import argparse
import ctypes
import math
import time
from typing import Any, ClassVar

import iceoryx2

MAX_DOF = 15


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


def mode_label(value: int | None) -> str:
    return {
        DeviceChannelMode.DISABLED: "disabled",
        DeviceChannelMode.ENABLED: "enabled",
        DeviceChannelMode.FREE_DRIVE: "free-drive",
        DeviceChannelMode.COMMAND_FOLLOWING: "command-following",
        DeviceChannelMode.IDENTIFYING: "identifying",
        None: "unknown",
    }.get(value, f"unknown({value})")


def now_us() -> int:
    """Wall-clock epoch microseconds, matching rollio cmd device's now_us()."""
    return int(time.time() * 1_000_000)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="cmd-device leader-state sine emulator (teleop path)")
    p.add_argument(
        "--topic",
        default="policy_cmd/joint/states/joint_position",
        help="Leader-state topic to publish (default: policy_cmd/joint/states/joint_position)",
    )
    p.add_argument("--dof", type=int, default=6, help="Leader joint vector length (default: 6)")
    p.add_argument("--joint", type=int, default=0, help="Joint index to oscillate (default: 0)")
    p.add_argument("--amplitude", type=float, default=0.3, help="Sine amplitude, rad (def: 0.3)")
    p.add_argument("--freq", type=float, default=0.25, help="Sine frequency, Hz (default: 0.25)")
    p.add_argument("--center", type=float, default=0.0, help="Sine center, rad (default: 0.0)")
    p.add_argument(
        "--center-at-current",
        action="store_true",
        help="Center the sine at the follower arm's current measured joint position.",
    )
    p.add_argument(
        "--rate",
        type=float,
        default=30.0,
        help="Leader publish rate, Hz (default: 30 = cmd channel control_frequency_hz). "
        "This is the cadence ruckig sees; sweep it to probe the jerk threshold.",
    )
    p.add_argument("--duration", type=float, default=0.0, help="Run seconds; 0 = until Ctrl-C")
    p.add_argument("--countdown", type=float, default=2.0, help="Abort window before publishing, s")
    p.add_argument(
        "--follower-state",
        default="airbot_play/arm/states/joint_position",
        help="Follower arm state topic for readback ('' to disable).",
    )
    p.add_argument(
        "--follower-mode",
        default="airbot_play/arm/info/mode",
        help="Follower arm info/mode topic for readback ('' to disable).",
    )
    return p.parse_args()


def open_publisher(node: Any, name: str, timeout_s: float = 10.0):
    """Open an existing JointVector15 service and create a publisher.

    Retries until the service exists, because the teleop-router / cmd device
    create it at startup (we deliberately do not create it ourselves so the
    QoS always matches the Rust side)."""
    deadline = time.monotonic() + timeout_s
    last_err: Exception | None = None
    while time.monotonic() < deadline:
        try:
            svc = (
                node.service_builder(iceoryx2.ServiceName.new(name))
                .publish_subscribe(JointVector15)
                .open()
            )
            return svc.publisher_builder().create()
        except Exception as exc:
            last_err = exc
            try:
                node.wait(iceoryx2.Duration.from_millis(100))
            except iceoryx2.NodeWaitFailure:
                break
    raise SystemExit(
        f"could not open leader topic {name!r}: {last_err}\n"
        "Is `rollio collect` (cmd device + teleop-router) running with this config?"
    )


def try_open_subscriber(node: Any, name: str, payload_type: Any):
    """Best-effort open of a readback topic; returns a subscriber or None."""
    if not name:
        return None
    try:
        svc = (
            node.service_builder(iceoryx2.ServiceName.new(name))
            .publish_subscribe(payload_type)
            .open()
        )
        return svc.subscriber_builder().create()
    except Exception:
        return None


def drain_joint_vector(subscriber: Any, dof: int) -> list[float] | None:
    if subscriber is None:
        return None
    latest: list[float] | None = None
    while True:
        sample = subscriber.receive()
        if sample is None:
            return latest
        payload = sample.payload().contents
        n = min(int(payload.len), dof)
        latest = [float(payload.values[i]) for i in range(n)] + [0.0] * (dof - n)


def drain_mode(subscriber: Any) -> int | None:
    if subscriber is None:
        return None
    latest: int | None = None
    while True:
        sample = subscriber.receive()
        if sample is None:
            return latest
        latest = int(sample.payload().contents.value)


def main() -> int:
    args = parse_args()
    if not (0 <= args.joint < args.dof):
        raise SystemExit(f"--joint must be in [0, {args.dof - 1}]")
    if args.rate <= 0:
        raise SystemExit("--rate must be > 0")

    iceoryx2.set_log_level_from_env_or(iceoryx2.LogLevel.Warn)
    node = iceoryx2.NodeBuilder.new().create(iceoryx2.ServiceType.Ipc)

    print(f"Opening leader topic {args.topic} ...")
    publisher = open_publisher(node, args.topic)
    follower_sub = try_open_subscriber(node, args.follower_state, JointVector15)
    mode_sub = try_open_subscriber(node, args.follower_mode, DeviceChannelMode)

    center = args.center
    if args.center_at_current:
        meas = None
        deadline = time.monotonic() + 2.0
        while meas is None and time.monotonic() < deadline:
            meas = drain_joint_vector(follower_sub, args.dof)
            if meas is None:
                try:
                    node.wait(iceoryx2.Duration.from_millis(50))
                except iceoryx2.NodeWaitFailure:
                    break
        if meas is None:
            print("warning: --center-at-current requested but no follower state; using --center.")
        else:
            center = meas[args.joint]

    peak_deg = math.degrees(args.amplitude)
    print("Plan (emulating cmd device leader output; teleop-router does the smoothing):")
    print(f"  topic    : {args.topic}  (JointVector15, len={args.dof})")
    print(
        f"  sine     : joint[{args.joint}] = {center:+.3f} + "
        f"{args.amplitude:.3f}*sin(2pi*{args.freq:.3f}*t) rad  (peak +/-{peak_deg:.1f} deg)"
    )
    print(f"  others   : 0.0 rad   |   leader rate: {args.rate:.1f} Hz")
    if args.countdown > 0:
        print(f"Publishing in {args.countdown:.1f}s - Ctrl-C now to abort.")
        try:
            time.sleep(args.countdown)
        except KeyboardInterrupt:
            print("\naborted; nothing published.")
            return 0

    period = iceoryx2.Duration.from_millis(max(int(1000.0 / args.rate), 1))
    two_pi_f = 2.0 * math.pi * args.freq
    last_ts = 0
    reported_mode: int | None = None
    follower_meas = [0.0] * args.dof
    last_status = 0.0
    cmd_joint = center

    start = time.monotonic()
    try:
        while True:
            t = time.monotonic() - start
            if args.duration > 0 and t >= args.duration:
                break

            payload = JointVector15()
            # Strictly-increasing timestamp: the router ignores a leader sample
            # whose timestamp equals the previous one (see run_router loop).
            ts = max(now_us(), last_ts + 1)
            last_ts = ts
            payload.timestamp_us = ts
            payload.len = args.dof
            cmd_joint = center + args.amplitude * math.sin(two_pi_f * t)
            payload.values[args.joint] = cmd_joint
            publisher.send_copy(payload)

            m = drain_joint_vector(follower_sub, args.dof)
            if m is not None:
                follower_meas = m
            rm = drain_mode(mode_sub)
            if rm is not None:
                reported_mode = rm

            now = time.monotonic()
            if now - last_status >= 0.5:
                last_status = now
                arm_mode = mode_label(reported_mode) if mode_sub is not None else "n/a"
                print(
                    f"\rt={t:6.2f}s leader[{args.joint}]={cmd_joint:+.3f} "
                    f"follower[{args.joint}]={follower_meas[args.joint]:+.3f} rad "
                    f"arm_mode={arm_mode:17s}",
                    end="",
                    flush=True,
                )

            try:
                node.wait(period)
            except iceoryx2.NodeWaitFailure:
                break
    except KeyboardInterrupt:
        pass

    print(
        "\nstopped publishing. The teleop-router will decelerate the follower to a "
        "stop after its leader-stale timeout (same as a websocket policy disconnect)."
    )
    if (
        mode_sub is not None
        and reported_mode is not None
        and reported_mode != DeviceChannelMode.COMMAND_FOLLOWING
    ):
        print(
            f"note: arm channel reported mode={mode_label(reported_mode)} (not "
            "command-following) - it would not have moved. Check the teleop setup."
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
