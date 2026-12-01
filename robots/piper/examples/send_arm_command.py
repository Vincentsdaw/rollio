"""Preview or publish one Rollio arm IPC command; never opens CAN.

Target offsets use a fresh published state. --execute publishes a command;
publication is not an acknowledgement of mode entry, motion or arrival.
"""

import argparse
import json
import math
import sys
import time

from rollio_device_piper.ipc.services import (
    command_topic,
    create_node,
    open_service,
    send,
    state_topic,
)
from rollio_device_piper.ipc.transport import drain_latest
from rollio_device_piper.ipc.types import DeviceChannelMode, JointVector15, Pose7

# A one-shot publisher must outlive the receiving loop's next poll. Targets
# have no application receipt topic; this grace is best-effort, not an ACK.
PUBLISHER_GRACE_S = 0.1


def publish_once(publisher, message):
    receivers = send(publisher, message)
    if receivers == 0:
        raise RuntimeError(
            "no IPC subscriber received this publication; start the motion runtime first"
        )
    return receivers


def wait_mode(subscriber, requested, *, timeout, sent_at):
    last_mode = None
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = drain_latest(subscriber, DeviceChannelMode)
        if msg is not None:
            last_mode = int(msg.value)
        if last_mode == requested and time.monotonic() - sent_at >= PUBLISHER_GRACE_S:
            return last_mode
        time.sleep(0.005)
    raise RuntimeError(
        f"mode request published but requested mode {requested} was not observed "
        f"(last info/mode={last_mode}); inspect runtime output; no automatic retry"
    )


def fresh_input(node, bus_root, *, pose, require_following, timeout):
    payload_type = Pose7 if pose else JointVector15
    state = "end_effector_pose" if pose else "joint_position"
    state_service = open_service(node, state_topic(bus_root, "arm", state), payload_type)
    subscriber = state_service.subscriber_builder().create()
    mode_service = open_service(node, f"{bus_root}/arm/info/mode", DeviceChannelMode, kind="mode")
    mode_subscriber = mode_service.subscriber_builder().create()
    latest, mode = None, None
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = drain_latest(subscriber, payload_type)
        if msg is not None:
            latest = msg
        msg = drain_latest(mode_subscriber, DeviceChannelMode)
        if msg is not None:
            mode = int(msg.value)
        if latest is not None:
            age = time.time() - latest.timestamp_us / 1e6
            if 0 <= age <= 0.2 and (not require_following or mode == 3):
                values = tuple(latest.values) if pose else tuple(latest.values[:6])
                if (not pose and latest.len != 6) or not all(math.isfinite(v) for v in values):
                    raise ValueError("invalid published arm state")
                return values
        time.sleep(0.005)
    raise RuntimeError(
        "timed out waiting for fresh arm state / CommandFollowing info; inspect runtime output"
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bus-root", default="piper")
    choice = parser.add_mutually_exclusive_group(required=True)
    choice.add_argument("--mode", choices=["disabled", "command-following"])
    choice.add_argument("--offset-deg", type=float, nargs=6)
    choice.add_argument("--offset-m", type=float, nargs=3)
    parser.add_argument(
        "--execute", action="store_true", help="publish to IPC; default previews only"
    )
    parser.add_argument("--timeout", type=float, default=3)
    args = parser.parse_args(argv)
    try:
        if not math.isfinite(args.timeout) or args.timeout <= 0:
            raise ValueError("timeout must be positive and finite")
        if args.mode is not None:
            value = 0 if args.mode == "disabled" else 3
            result = {"published": False, "requested_mode": args.mode, "mode_value": value}
            if args.execute:
                node = create_node()
                service = open_service(
                    node, f"{args.bus_root}/arm/control/mode", DeviceChannelMode, kind="mode"
                )
                info = open_service(
                    node, f"{args.bus_root}/arm/info/mode", DeviceChannelMode, kind="mode"
                )
                mode_subscriber = info.subscriber_builder().create()
                publisher = service.publisher_builder().create()
                sent_at = time.monotonic()
                receivers = publish_once(publisher, DeviceChannelMode(value))
                result["published"] = True
                result["subscriber_count"] = receivers
                result["observed_mode"] = wait_mode(
                    mode_subscriber, value, timeout=args.timeout, sent_at=sent_at
                )
                result["mode_observed"] = True
        else:
            pose = args.offset_m is not None
            offset = args.offset_m if pose else args.offset_deg
            if not all(math.isfinite(v) for v in offset):
                raise ValueError("offset must be finite")
            node = create_node()
            kind, payload = ("end_pose", Pose7) if pose else ("joint_position", JointVector15)
            # Open output before reading the fresh baseline so service setup
            # cannot make that baseline old before publication.
            service = (
                open_service(node, command_topic(args.bus_root, kind), payload)
                if args.execute
                else None
            )
            publisher = service.publisher_builder().create() if service is not None else None
            baseline = fresh_input(
                node, args.bus_root, pose=pose, require_following=args.execute, timeout=args.timeout
            )
            target = list(baseline)
            for i, delta in enumerate(offset):
                target[i] += delta if pose else math.radians(delta)
            message = payload.from_values(round(time.time() * 1e6), target)
            result = {
                "published": False,
                "command": kind,
                "measured_start": baseline,
                "target": target,
                "units": "xyz metres + quaternion xyzw" if pose else "rad",
            }
            if publisher is not None:
                result["subscriber_count"] = publish_once(publisher, message)
                result["published"] = True
                # Keep the shared-memory publisher segment alive for receiving
                # polls. Never resend the target or claim acceptance/arrival.
                time.sleep(PUBLISHER_GRACE_S)
                result["target_acceptance_verified"] = False
        print(json.dumps(result, allow_nan=False, indent=2))
        return 0
    except (RuntimeError, OSError, ValueError, ImportError) as exc:
        print(f"send_arm_command: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
