#!/usr/bin/env python3
"""Policy example: fixed-rate action loop via ``client.run_actions``.

Publishes actions on a steady, drift-corrected timer that is decoupled from
observation arrival -- and from H.264 decode, which now runs off the asyncio
event loop -- so the teleop-router receives regularly-timed leader samples.
This avoids the jerk caused by bursty, decode-stalled action publishing.
"""

from __future__ import annotations

import argparse
import asyncio

from demo_actions import demo_action_values
from env_reporting import EnvStateReporter
from rollio_policy_client import Client, ObservationSnapshot


async def connect(args: argparse.Namespace) -> Client:
    if args.transport == "websocket":
        return await Client.connect(
            transport="websocket",
            url=args.url,
            report_latency=args.report_latency,
            latency_report_period_s=args.latency_report_period,
        )
    return await Client.connect(
        transport="iceoryx2",
        bus_root=args.bus_root,
        manifest_timeout_s=args.manifest_timeout,
        report_latency=args.report_latency,
        latency_report_period_s=args.latency_report_period,
    )


def make_on_snapshot(args: argparse.Namespace):
    env_reporter = EnvStateReporter(args.env_report_period) if args.print_env else None

    def on_snapshot(snapshot: ObservationSnapshot, elapsed_s: float) -> None:
        if args.print_joints:
            for robot in snapshot.robots.values():
                shown = ", ".join(f"{v:.4f}" for v in robot.values[:6])
                print(f"joint {robot.name}/{robot.state_kind}: [{shown}]")
        if args.print_frame_meta:
            for image in snapshot.images.values():
                print(
                    f"image {image.name}: encoded={image.encoded_width}x{image.encoded_height} "
                    f"rgb={image.rgb_shape} keyframe={image.is_keyframe} "
                    f"bytes={image.payload_bytes}"
                )
        if env_reporter is not None:
            env_reporter.record_many(snapshot.states.values())
            env_reporter.maybe_report()

    return on_snapshot


async def run(args: argparse.Namespace) -> None:
    client = await connect(args)
    print(f"connected: device={client.manifest.device_name!r}")

    on_snapshot = (
        make_on_snapshot(args)
        if (args.print_joints or args.print_frame_meta or args.print_env)
        else None
    )
    actions_sent = 0
    try:
        actions_sent = await client.run_actions(
            demo_action_values,
            hz=args.action_hz,
            decode_images=args.decode_images,
            duration=args.duration if args.duration > 0 else None,
            on_snapshot=on_snapshot,
        )
    finally:
        await client.close()
        print(f"done: {actions_sent} actions")


def main() -> None:
    parser = argparse.ArgumentParser(description="Rollio policy client: fixed-rate action loop")
    parser.add_argument("--transport", choices=("websocket", "iceoryx2"), required=True)
    parser.add_argument("--url", default="ws://localhost:9100")
    parser.add_argument("--bus-root", default="policy")
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--action-hz", type=float, default=4.0)
    parser.add_argument("--manifest-timeout", type=float, default=5.0)
    parser.add_argument("--no-decode-h264", dest="decode_images", action="store_false")
    parser.add_argument("--print-joints", action="store_true")
    parser.add_argument("--print-frame-meta", action="store_true")
    parser.add_argument("--print-env", dest="print_env", action="store_true")
    parser.add_argument("--no-print-env", dest="print_env", action="store_false")
    parser.add_argument("--env-report-period", type=float, default=2.0)
    parser.add_argument("--report-latency", action="store_true")
    parser.add_argument("--latency-report-period", type=float, default=2.0)
    parser.set_defaults(decode_images=True, print_env=True)
    asyncio.run(run(parser.parse_args()))


if __name__ == "__main__":
    main()
