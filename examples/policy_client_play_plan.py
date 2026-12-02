#!/usr/bin/env python3
"""Plan a feasible joint trajectory with `airbot-play-plan` and play it on the
policy-cmd (joint) channel.

Pipeline:
  1. Read a planner request JSON (Cartesian waypoints + eef + options).
  2. Optionally seed it with the arm's CURRENT joint configuration (read from
     the first observation snapshot) so the planned trajectory starts where the
     arm actually is and the IK branch search is anchored there.
  3. Run the `airbot-play-plan` executable (JSON in -> JSON out) to get a
     feasible, in-limit, smooth joint trajectory.
  4. Stream that trajectory to the policy server as `joint_position` actions at
     a fixed rate, interpolating between samples by elapsed time.

This requires the cmd device to expose a JOINT leader channel (see
`config-cart-2.toml`, which now advertises `channel_type = "joint"` and a
`direct-joint` pairing to the AIRBOT arm). With a cartesian/endpose cmd channel
the arm would re-run IK on the follower side and defeat the whole point.

Examples:
  # plan only, print a summary (no robot/server needed)
  uv run policy_client_play_plan.py --plan-request plan.json --dry-run

  # plan (seeded from the live arm) and execute
  uv run policy_client_play_plan.py --transport websocket \
    --url ws://192.168.31.143:9100 --plan-request plan.json

`plan.json` is the planner request, e.g.:
  {
    "eef": "g2t",
    "waypoints": [
      { "time_from_start": 0.0, "pose": [0.28, 0.0, 0.22, 0.0, 0.0, 0.0, 1.0] },
      { "time_from_start": 1.5, "pose": [0.26, 0.17, 0.27, 0.70711, 0.0, 0.0, 0.70711] },
      { "time_from_start": 2.0, "pose": [0.36, 0.17, 0.27, 0.70711, 0.0, 0.0, 0.70711] }
    ],
    "output_dt": 0.02
  }
"""

from __future__ import annotations

import argparse
import asyncio
import bisect
import json
import subprocess
import sys
from pathlib import Path

from rollio_policy_client import Client, ManifestActionTarget, ObservationSnapshot

JOINT_STATE_KIND = "joint_position"
PARALLEL_STATE_KINDS = {"parallel_position", "parallel_velocity", "parallel_effort"}
DEFAULT_PLAN_BIN = "third_party/airbot-play-rust/target/debug/airbot-play-plan"


async def connect(args: argparse.Namespace) -> Client:
    if args.transport == "websocket":
        return await Client.connect(transport="websocket", url=args.url, report_latency=False)
    return await Client.connect(
        transport="iceoryx2",
        bus_root=args.bus_root,
        manifest_timeout_s=args.manifest_timeout,
        report_latency=False,
    )


def load_request(args: argparse.Namespace) -> dict:
    raw = sys.stdin.read() if args.plan_request == "-" else Path(args.plan_request).read_text()
    request = json.loads(raw)
    if args.eef is not None:
        request["eef"] = args.eef
    return request


def run_planner(plan_bin: str, request: dict) -> dict:
    proc = subprocess.run(
        [plan_bin],
        input=json.dumps(request),
        capture_output=True,
        text=True,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"airbot-play-plan exited {proc.returncode}:\n{proc.stderr.strip() or proc.stdout.strip()}"
        )
    return json.loads(proc.stdout)


def arm_joints_from_snapshot(snapshot: ObservationSnapshot | None) -> list[float] | None:
    if snapshot is None:
        return None
    for robot in snapshot.robots.values():
        if robot.state_kind == JOINT_STATE_KIND:
            values = [float(v) for v in robot.values[:6]]
            return values if len(values) == 6 else None
    return None


async def first_snapshot(client: Client, *, timeout_s: float) -> ObservationSnapshot | None:
    snapshots = client.snapshot(hz=10.0, decode_images=False)
    try:
        return await asyncio.wait_for(snapshots.__anext__(), timeout=timeout_s)
    except (StopAsyncIteration, TimeoutError):
        return None
    finally:
        await snapshots.aclose()


def make_interpolator(times: list[float], positions: list[list[float]]):
    """Linear interpolation of the joint trajectory by elapsed time, clamped at
    both ends."""

    def at(elapsed_s: float) -> list[float]:
        if elapsed_s <= times[0]:
            return list(positions[0])
        if elapsed_s >= times[-1]:
            return list(positions[-1])
        idx = bisect.bisect_right(times, elapsed_s)
        t0, t1 = times[idx - 1], times[idx]
        p0, p1 = positions[idx - 1], positions[idx]
        span = t1 - t0
        u = 0.0 if span <= 0.0 else (elapsed_s - t0) / span
        return [a + (b - a) * u for a, b in zip(p0, p1, strict=True)]

    return at


def make_policy(args: argparse.Namespace, at):
    def policy(
        snapshot: ObservationSnapshot,
        target: ManifestActionTarget,
        elapsed_s: float,
    ) -> list[float]:
        if target.state_kind == JOINT_STATE_KIND:
            joints = at(elapsed_s)
            return _fit(joints, target.value_len)
        if target.state_kind in PARALLEL_STATE_KINDS:
            return _fit([args.gripper], target.value_len)
        return [0.0] * max(target.value_len, 1)

    return policy


def _fit(values: list[float], length: int) -> list[float]:
    out = list(values[:length])
    if len(out) < length:
        out.extend([out[-1] if out else 0.0] * (length - len(out)))
    return out


def summarize(response: dict) -> None:
    diag = response.get("diagnostics", {})
    traj = response.get("trajectory", [])
    print(f"feasible: {response.get('feasible')}")
    print(f"eef: {diag.get('resolved_eef')}  waypoints: {len(response.get('waypoint_joints', []))}")
    print(
        f"samples: {len(traj)}  duration: {diag.get('realized_duration')}s  "
        f"rest-to-rest fallback: {diag.get('retime_rest_to_rest_fallback')}"
    )
    if response.get("reconfigurations"):
        print(f"reconfigurations: {response['reconfigurations']}")
    if response.get("infeasible"):
        print(f"infeasible: {response['infeasible']}")


async def run(args: argparse.Namespace) -> None:
    request = load_request(args)

    # Dry run: plan offline and print a summary; no server/robot needed (unless
    # the request already carries seed_joints).
    if args.dry_run:
        summarize(run_planner(args.plan_bin, request))
        return

    client = await connect(args)
    print(f"connected: device={client.manifest.device_name!r}")
    try:
        if args.seed_from_arm and "seed_joints" not in request:
            snapshot = await first_snapshot(client, timeout_s=args.manifest_timeout)
            joints = arm_joints_from_snapshot(snapshot)
            if joints is not None:
                request["seed_joints"] = joints
                shown = ", ".join(f"{v:.4f}" for v in joints)
                print(f"seeded plan from live arm joints: [{shown}]")
            else:
                print("warning: no joint_position observation; planning without a live seed")

        response = run_planner(args.plan_bin, request)
        summarize(response)
        if not response.get("feasible"):
            print("plan is infeasible; not executing", file=sys.stderr)
            return

        traj = response["trajectory"]
        if len(traj) < 2:
            print("trajectory too short to execute", file=sys.stderr)
            return
        times = [float(s["time"]) for s in traj]
        positions = [[float(v) for v in s["positions"]] for s in traj]
        at = make_interpolator(times, positions)
        duration = times[-1] + max(0.0, args.hold_final_s)

        print(f"executing {duration:.2f}s of joint trajectory at {args.action_hz} Hz...")
        sent = await client.run_actions(
            make_policy(args, at),
            hz=args.action_hz,
            decode_images=False,
            duration=duration,
        )
        print(f"done: {sent} actions")
    finally:
        await client.close()


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Plan a joint trajectory with airbot-play-plan and play it on the policy-cmd joint channel",
    )
    parser.add_argument("--transport", choices=("websocket", "iceoryx2"), default="websocket")
    parser.add_argument("--url", default="ws://192.168.31.143:9100")
    parser.add_argument("--bus-root", default="policy_cmd")
    parser.add_argument("--manifest-timeout", type=float, default=5.0)
    parser.add_argument(
        "--plan-request",
        required=True,
        help="path to the planner request JSON (Cartesian waypoints + eef + options), or '-' for stdin",
    )
    parser.add_argument(
        "--plan-bin",
        default=DEFAULT_PLAN_BIN,
        help=f"path to the airbot-play-plan executable (default: {DEFAULT_PLAN_BIN})",
    )
    parser.add_argument("--eef", default=None, help="override the eef label in the request")
    parser.add_argument(
        "--action-hz",
        type=float,
        default=30.0,
        help="rate to stream joint actions (match the cmd channel control_frequency_hz)",
    )
    parser.add_argument(
        "--gripper",
        type=float,
        default=0.08,
        help="constant gripper (parallel_position) command in metres (default open)",
    )
    parser.add_argument(
        "--hold-final-s",
        type=float,
        default=0.5,
        help="seconds to hold the final joint configuration after the trajectory ends",
    )
    parser.add_argument(
        "--no-seed-from-arm",
        dest="seed_from_arm",
        action="store_false",
        help="do not seed the plan from the live arm joints (use the request's seed or none)",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="plan and print a summary without connecting / executing",
    )
    parser.set_defaults(seed_from_arm=True)
    asyncio.run(run(parser.parse_args()))


if __name__ == "__main__":
    main()
