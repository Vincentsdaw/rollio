"""Subscribe to PiPER state topics without opening CAN or importing the SDK."""

import argparse
import json
import math
import sys
import time

from rollio_device_piper.ipc.services import create_node, open_service, state_topic
from rollio_device_piper.ipc.types import DeviceChannelMode, JointVector15, ParallelVector2, Pose7


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bus-root", default="piper")
    parser.add_argument("--channel", choices=["arm", "gripper", "both"], default="both")
    output = parser.add_mutually_exclusive_group()
    output.add_argument("--modes", action="store_true", help="observe channel info/mode replies")
    output.add_argument(
        "--pose", action="store_true", help="subscribe to arm Pose7 instead of joint_position"
    )
    parser.add_argument(
        "--live", action="store_true", help="skip state samples dated before this invocation"
    )
    parser.add_argument("--count", type=int, default=10, help="total messages before exit")
    parser.add_argument(
        "--timeout", type=float, default=10.0, help="overall wait budget in seconds"
    )
    args = parser.parse_args()
    if args.count <= 0 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--count and --timeout must be positive finite values")
    if args.live and args.modes:
        parser.error("--live requires timestamped states; mode replies have no timestamp")
    started_us = time.time_ns() // 1000
    node = create_node()
    services, subscribers = [], []
    for name, state, payload in [
        (
            "arm",
            "end_effector_pose" if args.pose else "joint_position",
            Pose7 if args.pose else JointVector15,
        ),
        ("gripper", "parallel_position", ParallelVector2),
    ]:
        if args.channel not in {name, "both"}:
            continue
        if args.modes:
            topic = f"{args.bus_root}/{name}/info/mode"
            service = open_service(node, topic, DeviceChannelMode, kind="mode")
        else:
            topic = state_topic(args.bus_root, name, state)
            service = open_service(node, topic, payload)
        services.append(service)
        subscribers.append((topic, service.subscriber_builder().create()))
    deadline = time.monotonic() + args.timeout
    received = 0
    try:
        while time.monotonic() < deadline:
            for topic, subscriber in subscribers:
                while (sample := subscriber.receive()) is not None:
                    payload = sample.payload().contents
                    if args.modes:
                        row = {"topic": topic, "mode": payload.value}
                    else:
                        if args.live and payload.timestamp_us < started_us:
                            continue
                        length = 7 if isinstance(payload, Pose7) else payload.len
                        if not 0 < length <= len(payload.values):
                            raise RuntimeError(f"invalid payload length on {topic}")
                        row = {
                            "topic": topic,
                            "timestamp_us": payload.timestamp_us,
                            "values": list(payload.values)[:length],
                        }
                    print(json.dumps(row), flush=True)
                    received += 1
                    if received >= args.count:
                        return 0
            time.sleep(0.01)
        print(f"Timed out after receiving {received}/{args.count} messages", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
