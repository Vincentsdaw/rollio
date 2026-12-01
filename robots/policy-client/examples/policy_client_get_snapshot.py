#!/usr/bin/env python3
"""Policy example using ``for snapshot in client.get_snapshot()``."""

from __future__ import annotations

import argparse
import time

from demo_actions import demo_action_values
from rollio_policy_client import Client


def print_snapshot(snapshot, args: argparse.Namespace) -> None:
    if args.print_joints:
        for robot in snapshot.robots.values():
            shown = ", ".join(f"{v:.4f}" for v in robot.values[:6])
            print(f"joint {robot.name}/{robot.state_kind}: [{shown}]")
    if args.print_frame_meta:
        for image in snapshot.images.values():
            print(
                f"image {image.name}: "
                f"encoded={image.encoded_width}x{image.encoded_height} "
                f"rgb={image.rgb_shape} keyframe={image.is_keyframe} "
                f"bytes={image.payload_bytes}"
            )


def connect(args: argparse.Namespace):
    if args.transport == "websocket":
        return Client.connect_sync(
            transport="websocket",
            url=args.url,
            report_latency=args.report_latency,
            latency_report_period_s=args.latency_report_period,
        )
    return Client.connect_sync(
        transport="iceoryx2",
        bus_root=args.bus_root,
        manifest_timeout_s=args.manifest_timeout,
        report_latency=args.report_latency,
        latency_report_period_s=args.latency_report_period,
    )


def run(args: argparse.Namespace) -> None:
    client = connect(args)
    print(f"connected: device={client.manifest.device_name!r}")

    start = time.monotonic()
    actions_sent = 0
    try:
        for snapshot in client.get_snapshot(
            hz=args.action_hz,
            timeout=args.timeout,
            decode_images=args.decode_images,
        ):
            elapsed_s = time.monotonic() - start
            if args.duration > 0 and elapsed_s >= args.duration:
                break

            print_snapshot(snapshot, args)
            for target in client.action_targets:
                client.publish_action(
                    target,
                    values=demo_action_values(snapshot, target, elapsed_s),
                    source=snapshot,
                    observation_recv_ts_us=snapshot.recv_ts_us,
                )
                actions_sent += 1
    finally:
        client.close()
        print(f"done: {actions_sent} actions")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Rollio policy client using get_snapshot()",
    )
    parser.add_argument("--transport", choices=("websocket", "iceoryx2"), required=True)
    parser.add_argument("--url", default="ws://localhost:9100")
    parser.add_argument("--bus-root", default="policy")
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--action-hz", type=float, default=4.0)
    parser.add_argument("--timeout", type=float, default=0.01)
    parser.add_argument("--manifest-timeout", type=float, default=5.0)
    parser.add_argument("--no-decode-h264", dest="decode_images", action="store_false")
    parser.add_argument("--print-joints", action="store_true")
    parser.add_argument("--print-frame-meta", action="store_true")
    parser.add_argument("--report-latency", action="store_true")
    parser.add_argument("--latency-report-period", type=float, default=2.0)
    parser.set_defaults(decode_images=True)
    run(parser.parse_args())


if __name__ == "__main__":
    main()
