#!/usr/bin/env python3
"""Print the AIRBOT Play arm's current end-effector pose over the policy-cmd
transport (websocket by default).

This is strictly READ-ONLY: it subscribes to the observation snapshot stream
and never publishes an action, so the arm does not move. It reports the same
``end_effector_pose`` observation that ``policy_client_open_door_plan.py`` reads
(``[x, y, z, qx, qy, qz, qw]``), plus any joint / gripper observations the
manifest exposes.

Run (one shot):
  uv run policy_client_print_pose.py \
    --transport websocket --url ws://192.168.31.143:9100

Stream at 10 Hz until Ctrl-C:
  uv run policy_client_print_pose.py \
    --transport websocket --url ws://192.168.31.143:9100 --watch --hz 10
"""

from __future__ import annotations

import argparse
import asyncio
import math

from rollio_policy_client import Client, ObservationSnapshot

POSE_STATE_KIND = "end_effector_pose"
JOINT_STATE_KIND = "joint_position"


async def connect(args: argparse.Namespace) -> Client:
    if args.transport == "websocket":
        return await Client.connect(
            transport="websocket",
            url=args.url,
            report_latency=False,
        )
    return await Client.connect(
        transport="iceoryx2",
        bus_root=args.bus_root,
        manifest_timeout_s=args.manifest_timeout,
        report_latency=False,
    )


def quat_to_euler_deg(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    """ZYX intrinsic (roll about x, pitch about y, yaw about z), degrees."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    sin_pitch = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def print_snapshot(snapshot: ObservationSnapshot, *, tick: int) -> None:
    timestamp_us = None
    for robot in snapshot.robots.values():
        timestamp_us = getattr(robot, "timestamp_us", None) or timestamp_us

    header = f"[#{tick}]"
    if timestamp_us is not None:
        header += f" t={timestamp_us} us"
    print(header)

    pose_robot = None
    for robot in snapshot.robots.values():
        values = [float(v) for v in robot.values]
        shown = ", ".join(f"{v:+.4f}" for v in values)
        print(f"  {robot.name} [{robot.state_kind}]: [{shown}]")
        if robot.state_kind == POSE_STATE_KIND and pose_robot is None:
            pose_robot = values

    if pose_robot is not None:
        vals = (pose_robot + [0.0] * 7)[:7]
        x, y, z, qx, qy, qz, qw = vals
        roll, pitch, yaw = quat_to_euler_deg(qx, qy, qz, qw)
        print(
            f"  -> pos (m):  x={x:+.4f} y={y:+.4f} z={z:+.4f}\n"
            f"  -> quat xyzw: [{qx:+.4f}, {qy:+.4f}, {qz:+.4f}, {qw:+.4f}]\n"
            f"  -> rpy (deg): roll={roll:+.2f} pitch={pitch:+.2f} yaw={yaw:+.2f}"
        )
    else:
        print(f"  (no {POSE_STATE_KIND!r} observation in this snapshot)")
    print()


async def run(args: argparse.Namespace) -> None:
    client = await connect(args)
    print(f"connected: device={client.manifest.device_name!r}")
    observations = getattr(client.manifest, "observations", None)
    if observations is not None:
        kinds = sorted({getattr(o, "state_kind", None) or "?" for o in observations})
        print(f"observation kinds: {kinds}")

    snapshots = client.snapshot(hz=args.hz, decode_images=False)
    tick = 0
    try:
        async for snapshot in snapshots:
            tick += 1
            print_snapshot(snapshot, tick=tick)
            if not args.watch and tick >= args.count:
                break
    except (KeyboardInterrupt, asyncio.CancelledError):
        pass
    finally:
        await snapshots.aclose()
        await client.close()


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Print the AIRBOT Play arm pose over the policy-cmd transport (read-only)",
    )
    parser.add_argument("--transport", choices=("websocket", "iceoryx2"), default="websocket")
    parser.add_argument("--url", default="ws://192.168.31.143:9100")
    parser.add_argument("--bus-root", default="policy_cmd")
    parser.add_argument("--manifest-timeout", type=float, default=5.0)
    parser.add_argument("--hz", type=float, default=5.0, help="snapshot poll rate")
    parser.add_argument(
        "--count",
        type=int,
        default=1,
        help="number of snapshots to print before exiting (ignored with --watch)",
    )
    parser.add_argument(
        "--watch",
        action="store_true",
        help="keep streaming snapshots until interrupted",
    )
    asyncio.run(run(parser.parse_args()))


if __name__ == "__main__":
    main()
