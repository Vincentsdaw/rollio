#!/usr/bin/env python3
"""Cartesian policy example: sweep the end-effector with a sine wave.

Mirrors ``policy_client_obs.py`` (fixed-rate ``client.run_actions`` loop) but
the policy emits end-effector pose actions driven by a sine in time about the
arm's home pose. ``--axis x|y|z`` translates a straight line along that
cartesian axis; ``--axis roll|pitch|yaw`` rotates about the base x/y/z axis
(default amplitude pi/6). The other pose components are held fixed.

Intended for the cartesian cmd config (``config/cmd-cora-airbot-g2t-cartesian.toml``)
whose policy_cmd channel is an ``endpose`` channel publishing ``end_effector_pose``.

If the cmd device also exposes a dof=1 g2t (``parallel_position``) channel, this
policy drives it with a square wave that opens/closes on ``--gripper-period``
(default 1 s full cycle). Channels that are neither pose nor gripper are held
steady.

Run:
  uv run robots/policy-client/examples/policy_client_pose_z_sine.py \
    --transport websocket --url ws://localhost:9100 --axis yaw
"""

from __future__ import annotations

import argparse
import asyncio
import math

from demo_actions import (
    GRIPPER_CLOSED_M,
    GRIPPER_OPEN_M,
    HOME_EE_POSE,
    POSE_AXIS_INDEX,
    POSE_ROTATION_AXIS_INDEX,
    gripper_toggle_position,
    is_gripper_target,
    is_pose_target,
    pose_axis_sine_trajectory,
    pose_rotation_sine_trajectory,
)
from rollio_policy_client import Client, ManifestActionTarget, ObservationSnapshot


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


def make_policy(args: argparse.Namespace):
    home = list(HOME_EE_POSE)

    def gripper_values(target: ManifestActionTarget, elapsed_s: float) -> list[float]:
        # Square-wave open/close. ``--gripper-period`` is the full close→open→
        # close cycle, so the toggle interval (time per state) is half of it.
        values = [0.0] * max(target.value_len, 1)
        values[0] = gripper_toggle_position(
            elapsed_s,
            closed_m=args.gripper_closed,
            open_m=args.gripper_open,
            interval_s=args.gripper_period / 2.0,
        )
        return values

    if args.axis in POSE_ROTATION_AXIS_INDEX:
        # Rotate about a base axis with a sine angle; position held at home.
        rot_axis = POSE_ROTATION_AXIS_INDEX[args.axis]

        def policy(
            snapshot: ObservationSnapshot,
            target: ManifestActionTarget,
            elapsed_s: float,
        ) -> list[float]:
            if is_pose_target(target):
                return pose_rotation_sine_trajectory(
                    elapsed_s,
                    rot_axis=rot_axis,
                    home=home,
                    amplitude_rad=args.rot_amplitude,
                    period_s=args.period,
                )
            if is_gripper_target(target):
                return gripper_values(target, elapsed_s)
            return [0.0] * max(target.value_len, 1)

        return policy

    # Translate args.axis about the home pose; other components stay at home.
    # The sine origin defaults to the home value on that axis (0.29) unless
    # --center overrides it.
    axis_index = POSE_AXIS_INDEX[args.axis]
    if args.center is not None:
        home[axis_index] = args.center

    def policy(
        snapshot: ObservationSnapshot,
        target: ManifestActionTarget,
        elapsed_s: float,
    ) -> list[float]:
        if is_pose_target(target):
            return pose_axis_sine_trajectory(
                elapsed_s,
                axis=axis_index,
                home=home,
                amplitude_m=args.amplitude,
                period_s=args.period,
            )
        if is_gripper_target(target):
            return gripper_values(target, elapsed_s)
        return [0.0] * max(target.value_len, 1)

    return policy


def make_on_snapshot(args: argparse.Namespace):
    def on_snapshot(snapshot: ObservationSnapshot, elapsed_s: float) -> None:
        if args.print_pose:
            for robot in snapshot.robots.values():
                if robot.state_kind == "end_effector_pose":
                    shown = ", ".join(f"{v:.4f}" for v in robot.values[:7])
                    print(f"pose {robot.name}: [{shown}]")
        if args.print_frame_meta:
            for image in snapshot.images.values():
                print(
                    f"image {image.name}: encoded={image.encoded_width}x{image.encoded_height} "
                    f"rgb={image.rgb_shape} keyframe={image.is_keyframe} "
                    f"bytes={image.payload_bytes}"
                )

    return on_snapshot


async def run(args: argparse.Namespace) -> None:
    client = await connect(args)
    print(f"connected: device={client.manifest.device_name!r}")

    on_snapshot = make_on_snapshot(args) if (args.print_pose or args.print_frame_meta) else None
    actions_sent = 0
    try:
        actions_sent = await client.run_actions(
            make_policy(args),
            hz=args.action_hz,
            decode_images=args.decode_images,
            duration=args.duration if args.duration > 0 else None,
            on_snapshot=on_snapshot,
        )
    finally:
        await client.close()
        print(f"done: {actions_sent} actions")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Rollio policy client: cartesian single-axis sine sweep",
    )
    parser.add_argument("--transport", choices=("websocket", "iceoryx2"), required=True)
    parser.add_argument("--url", default="ws://localhost:9100")
    parser.add_argument("--bus-root", default="policy")
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--action-hz", type=float, default=4.0)
    parser.add_argument("--manifest-timeout", type=float, default=5.0)
    parser.add_argument(
        "--axis",
        choices=("x", "y", "z", "roll", "pitch", "yaw"),
        default="z",
        help="motion to sweep: x/y/z translate a cartesian axis; "
        "roll/pitch/yaw rotate about the base x/y/z axis (default: z)",
    )
    parser.add_argument(
        "--center",
        type=float,
        default=None,
        help="origin (centre) of the sine on the chosen translation axis in "
        "metres; defaults to the home pose value. Ignored for rotation modes",
    )
    parser.add_argument(
        "--amplitude",
        type=float,
        default=0.05,
        help="translation sine amplitude in metres about the centre",
    )
    parser.add_argument(
        "--rot-amplitude",
        type=float,
        default=math.pi / 6.0,
        help="rotation sine amplitude in radians (default: pi/6); used with --axis roll/pitch/yaw",
    )
    parser.add_argument(
        "--period",
        type=float,
        default=4.0,
        help="sine period in seconds",
    )
    parser.add_argument(
        "--gripper-period",
        type=float,
        default=1.0,
        help="full open/close cycle period in seconds for the g2t channel "
        "(default: 1.0; toggles state every period/2)",
    )
    parser.add_argument(
        "--gripper-open",
        type=float,
        default=GRIPPER_OPEN_M,
        help=f"g2t open position in metres (default: {GRIPPER_OPEN_M})",
    )
    parser.add_argument(
        "--gripper-closed",
        type=float,
        default=GRIPPER_CLOSED_M,
        help=f"g2t closed position in metres (default: {GRIPPER_CLOSED_M})",
    )
    parser.add_argument("--no-decode-h264", dest="decode_images", action="store_false")
    parser.add_argument("--print-pose", action="store_true")
    parser.add_argument("--print-frame-meta", action="store_true")
    parser.add_argument("--report-latency", action="store_true")
    parser.add_argument("--latency-report-period", type=float, default=2.0)
    parser.set_defaults(decode_images=True)
    asyncio.run(run(parser.parse_args()))


if __name__ == "__main__":
    main()
