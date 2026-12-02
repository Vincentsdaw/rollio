#!/usr/bin/env python3
"""Policy example using ``async for obs in client.obs()`` with random joint targets."""

from __future__ import annotations

import argparse
import asyncio
import random
import time

from demo_actions import demo_action_values
from env_reporting import EnvStateReporter
from rollio_policy_client import (
    Client,
    ImageInput,
    ObservationSnapshot,
    RobotInput,
    TypedStateInput,
)


def now_us() -> int:
    return int(time.time() * 1_000_000)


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


def robot_key(robot: RobotInput) -> str:
    return f"{robot.name}/{robot.state_kind}"


def print_obs(obs: RobotInput | ImageInput | TypedStateInput, args: argparse.Namespace) -> None:
    if isinstance(obs, RobotInput) and args.print_joints:
        shown = ", ".join(f"{v:.4f}" for v in obs.values[:6])
        print(f"joint {obs.name}/{obs.state_kind}: [{shown}]")
    if isinstance(obs, ImageInput) and args.print_frame_meta:
        print(
            f"image {obs.name}: encoded={obs.encoded_width}x{obs.encoded_height} "
            f"rgb={obs.rgb_shape} keyframe={obs.is_keyframe} bytes={obs.payload_bytes}"
        )


async def run(args: argparse.Namespace) -> None:
    rng = random.Random(args.seed)
    client = await connect(args)
    print(f"connected: device={client.manifest.device_name!r}")

    robots: dict[str, RobotInput] = {}
    images: dict[str, ImageInput] = {}
    states: dict[str, TypedStateInput] = {}
    start = time.monotonic()
    next_action = start
    action_interval = 1.0 / args.action_hz
    actions_sent = 0
    env_reporter = EnvStateReporter(args.env_report_period) if args.print_env else None

    try:
        async for obs in client.obs(decode_images=args.decode_images):
            elapsed_s = time.monotonic() - start
            if args.duration > 0 and elapsed_s >= args.duration:
                break

            print_obs(obs, args)
            if isinstance(obs, RobotInput):
                robots[robot_key(obs)] = obs
            elif isinstance(obs, ImageInput):
                images[obs.name] = obs
            else:
                states[obs.name] = obs
                if env_reporter is not None:
                    env_reporter.record(obs)

            if env_reporter is not None:
                env_reporter.maybe_report()

            if time.monotonic() < next_action:
                continue

            snapshot = ObservationSnapshot.from_latest(
                robots,
                images,
                states,
                tick_ts_us=now_us(),
            )
            for target in client.action_targets:
                values = demo_action_values(
                    snapshot,
                    target,
                    elapsed_s,
                    joint0_value=rng.uniform(args.joint0_min, args.joint0_max),
                )
                if args.print_actions:
                    shown = ", ".join(f"{v:.4f}" for v in values[:6])
                    print(f"action {target.name}: [{shown}]")
                await client.publish_action(
                    target,
                    values=values,
                    source=snapshot,
                    observation_recv_ts_us=snapshot.recv_ts_us,
                )
                actions_sent += 1
            next_action += action_interval
    finally:
        await client.close()
        print(f"done: {actions_sent} actions")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Rollio policy client using obs() with random joint-0 targets",
    )
    parser.add_argument("--transport", choices=("websocket", "iceoryx2"), required=True)
    parser.add_argument("--url", default="ws://localhost:9100")
    parser.add_argument("--bus-root", default="policy")
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--action-hz", type=float, default=4.0)
    parser.add_argument("--manifest-timeout", type=float, default=5.0)
    parser.add_argument(
        "--joint0-min",
        type=float,
        default=-0.5235987756,
        help="Lower bound for motor #1 / joint index 0 (default: -pi/6 rad)",
    )
    parser.add_argument(
        "--joint0-max",
        type=float,
        default=0.5235987756,
        help="Upper bound for motor #1 / joint index 0 (default: +pi/6 rad)",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="Optional RNG seed for reproducible random targets",
    )
    parser.add_argument("--no-decode-h264", dest="decode_images", action="store_false")
    parser.add_argument("--print-joints", action="store_true")
    parser.add_argument("--print-frame-meta", action="store_true")
    parser.add_argument("--print-actions", action="store_true")
    parser.add_argument("--print-env", dest="print_env", action="store_true")
    parser.add_argument("--no-print-env", dest="print_env", action="store_false")
    parser.add_argument("--env-report-period", type=float, default=2.0)
    parser.add_argument("--report-latency", action="store_true")
    parser.add_argument("--latency-report-period", type=float, default=2.0)
    parser.set_defaults(decode_images=True, print_env=True)
    asyncio.run(run(parser.parse_args()))


if __name__ == "__main__":
    main()
