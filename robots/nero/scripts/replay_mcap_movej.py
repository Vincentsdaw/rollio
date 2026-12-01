#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "mcap>=1.3",
#   "numpy>=1.26",
#   "python-can>=4.0",
# ]
# ///
"""Replay one Rollio MCAP action timeline on a real AGX Nero at 30 Hz.

The arm comes from the recorded ``joint_position_ik`` action and is sent only
through ``robot.move_j``.  The gripper comes from the recorded ``parallel_mit``
action and is sent through ``move_gripper_m``.  Both action streams are aligned
by their MCAP log timestamps on one fixed 30 Hz timeline.  Each tick uses the
latest action at or before that tick (zero-order hold); values are never
interpolated.

The default is an offline dry run.  Real motion requires ``--execute`` and an
interactive confirmation.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from mcap.reader import make_reader

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT / "robots" / "nero" / "src"))
sys.path.insert(0, str(REPO_ROOT / "third_party" / "pyAgxArm"))

from rollio_device_nero.firmware import create_nero_arm_config  # noqa: E402
from rollio_device_nero.query import (  # noqa: E402
    ARM_JOINT_POSITION_MAX,
    ARM_JOINT_POSITION_MIN,
)

from visualize_mcap_episode import parse_joint_states  # noqa: E402

ARM_TOPIC = "/action/nero/arm/joint_position_ik"
GRIPPER_TOPIC = "/action/nero/gripper/parallel_mit"
ARM_DOF = 7
GRIPPER_MIN_M = 0.0
GRIPPER_MAX_M = 0.10
DEFAULT_EPISODE = (
    REPO_ROOT / "output/xrobot-nero-paxini-dual-rgb-collect-z180" / "episode_000176/episode.mcap"
)


@dataclass(frozen=True)
class ReplayTrajectory:
    times_s: np.ndarray
    joints_rad: np.ndarray
    gripper_width_m: np.ndarray
    arm_source_count: int
    gripper_source_count: int
    arm_first_offset_s: float
    arm_last_offset_s: float
    gripper_first_offset_s: float
    gripper_last_offset_s: float

    @property
    def duration_s(self) -> float:
        return float(self.times_s[-1] - self.times_s[0])


def resolve_mcap(path: Path) -> Path:
    resolved = path.expanduser().resolve()
    if resolved.is_dir():
        resolved = resolved / "episode.mcap"
    if not resolved.is_file():
        raise FileNotFoundError(resolved)
    return resolved


def load_topic(path: Path, topic: str) -> tuple[np.ndarray, np.ndarray]:
    records: list[tuple[int, np.ndarray]] = []
    with path.open("rb") as stream:
        reader = make_reader(stream)
        for _schema, channel, message in reader.iter_messages(log_time_order=False):
            if channel.topic != topic:
                continue
            _names, fields = parse_joint_states(bytes(message.data))
            positions = np.asarray(fields[:, 0], dtype=np.float64)
            records.append((int(message.log_time), positions))

    if not records:
        raise ValueError(f"MCAP has no messages on {topic}")

    records.sort(key=lambda record: record[0])
    # Keep the final value if a timestamp occurs more than once.
    deduplicated: dict[int, np.ndarray] = {timestamp: values for timestamp, values in records}
    timestamps_ns = np.asarray(sorted(deduplicated), dtype=np.int64)
    values = np.stack([deduplicated[int(timestamp)] for timestamp in timestamps_ns])
    if not np.all(np.isfinite(values)):
        raise ValueError(f"{topic} contains missing or non-finite positions")
    return timestamps_ns, values


def hold_indices(source_ns: np.ndarray, ticks_ns: np.ndarray) -> np.ndarray:
    """Latest source index at or before every tick, clamped at both ends."""
    return np.clip(np.searchsorted(source_ns, ticks_ns, side="right") - 1, 0, len(source_ns) - 1)


def align_actions_at_rate(path: Path, fps: float) -> ReplayTrajectory:
    arm_ns, arm_values = load_topic(path, ARM_TOPIC)
    gripper_ns, gripper_values = load_topic(path, GRIPPER_TOPIC)
    if arm_values.shape[1] != ARM_DOF:
        raise ValueError(f"expected {ARM_DOF} arm joints, got shape {arm_values.shape}")
    if gripper_values.shape[1] != 1:
        raise ValueError(f"expected one gripper width, got shape {gripper_values.shape}")

    arm_count = len(arm_values)
    gripper_count = len(gripper_values)
    start_ns = min(int(arm_ns[0]), int(gripper_ns[0]))
    stop_ns = max(int(arm_ns[-1]), int(gripper_ns[-1]))
    period_ns = round(1e9 / fps)
    frame_count = math.ceil((stop_ns - start_ns) / period_ns) + 1
    ticks_ns = start_ns + np.arange(frame_count, dtype=np.int64) * period_ns

    # Timestamp alignment only. There is no interpolation of action values.
    joints = arm_values[hold_indices(arm_ns, ticks_ns)].copy()
    gripper = gripper_values[hold_indices(gripper_ns, ticks_ns), 0].copy()
    return ReplayTrajectory(
        times_s=(ticks_ns - start_ns).astype(np.float64) / 1e9,
        joints_rad=joints,
        gripper_width_m=gripper,
        arm_source_count=arm_count,
        gripper_source_count=gripper_count,
        arm_first_offset_s=(int(arm_ns[0]) - start_ns) / 1e9,
        arm_last_offset_s=(int(arm_ns[-1]) - start_ns) / 1e9,
        gripper_first_offset_s=(int(gripper_ns[0]) - start_ns) / 1e9,
        gripper_last_offset_s=(int(gripper_ns[-1]) - start_ns) / 1e9,
    )


def validate_trajectory(trajectory: ReplayTrajectory, max_joint_step_rad: float) -> None:
    lower = np.asarray(ARM_JOINT_POSITION_MIN, dtype=np.float64)
    upper = np.asarray(ARM_JOINT_POSITION_MAX, dtype=np.float64)
    if np.any(trajectory.joints_rad < lower) or np.any(trajectory.joints_rad > upper):
        bad = np.argwhere((trajectory.joints_rad < lower) | (trajectory.joints_rad > upper))[0]
        frame, joint = int(bad[0]), int(bad[1])
        raise ValueError(
            f"joint limit violation at frame {frame}, j{joint + 1}: "
            f"{trajectory.joints_rad[frame, joint]:.6f} rad"
        )
    if np.any(trajectory.gripper_width_m < GRIPPER_MIN_M) or np.any(
        trajectory.gripper_width_m > GRIPPER_MAX_M
    ):
        raise ValueError("gripper trajectory leaves the supported [0.0, 0.10] m range")

    steps = np.abs(np.diff(trajectory.joints_rad, axis=0))
    if steps.size and float(np.max(steps)) > max_joint_step_rad:
        frame, joint = np.unravel_index(int(np.argmax(steps)), steps.shape)
        raise ValueError(
            f"joint step is too large between frames {frame} and {frame + 1}: "
            f"j{joint + 1} changes {steps[frame, joint]:.6f} rad "
            f"(limit {max_joint_step_rad:.6f})"
        )


def print_summary(path: Path, trajectory: ReplayTrajectory, fps: float) -> None:
    steps = np.abs(np.diff(trajectory.joints_rad, axis=0))
    gripper_steps = np.abs(np.diff(trajectory.gripper_width_m))
    max_joint_step = float(np.max(steps)) if steps.size else 0.0
    max_gripper_step = float(np.max(gripper_steps)) if gripper_steps.size else 0.0
    print(f"MCAP: {path}")
    print(f"source topics: {ARM_TOPIC}, {GRIPPER_TOPIC}")
    print(
        f"source actions: arm={trajectory.arm_source_count}, gripper={trajectory.gripper_source_count}"
    )
    print(
        "source action windows [s]: "
        f"arm={trajectory.arm_first_offset_s:.3f}..{trajectory.arm_last_offset_s:.3f}, "
        f"gripper={trajectory.gripper_first_offset_s:.3f}..{trajectory.gripper_last_offset_s:.3f}"
    )
    print(
        f"replay: {len(trajectory.times_s)} ticks, {fps:g} Hz "
        f"({1000.0 / fps:.3f} ms/tick), {trajectory.duration_s:.3f} s"
    )
    print("alignment: timestamp-based zero-order hold; no action-value interpolation")
    print("arm first [rad]: " + " ".join(f"{value:+.5f}" for value in trajectory.joints_rad[0]))
    print("arm last  [rad]: " + " ".join(f"{value:+.5f}" for value in trajectory.joints_rad[-1]))
    print(
        f"arm range [rad]: {float(np.min(trajectory.joints_rad)):+.5f} .. "
        f"{float(np.max(trajectory.joints_rad)):+.5f}; "
        f"max 30 Hz step: {max_joint_step:.6f} rad"
    )
    print(
        f"gripper range: {float(np.min(trajectory.gripper_width_m)):.5f} .. "
        f"{float(np.max(trajectory.gripper_width_m)):.5f} m; "
        f"max 30 Hz step: {max_gripper_step:.6f} m"
    )


def reject_competing_nero_driver() -> None:
    needle = "rollio-device-agx-nero"
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit() or int(entry.name) == os.getpid():
            continue
        try:
            command = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if needle in command:
            raise RuntimeError(f"another Nero driver is running (pid={entry.name}): {command}")


def read_current_joints(robot: object, timeout_s: float = 3.0) -> np.ndarray:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        feedback = robot.get_joint_angles()
        if feedback is not None and isinstance(feedback.msg, list) and len(feedback.msg) >= ARM_DOF:
            joints = np.asarray(feedback.msg[:ARM_DOF], dtype=np.float64)
            if np.all(np.isfinite(joints)):
                return joints
        time.sleep(0.01)
    raise RuntimeError("timed out waiting for seven-joint feedback")


def enable_arm(robot: object, timeout_s: float = 5.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if robot.enable(timeout=0.0):
            return
        time.sleep(0.02)
    raise RuntimeError("Nero did not report all joints enabled")


def align_to_first_frame(
    robot: object,
    gripper: object,
    first_joints: np.ndarray,
    first_width_m: float,
    gripper_force_n: float,
    tolerance_rad: float,
    timeout_s: float,
) -> None:
    robot.move_j(first_joints.tolist())
    gripper.move_gripper_m(value=float(first_width_m), force=gripper_force_n)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        error = float(np.max(np.abs(read_current_joints(robot, timeout_s=0.5) - first_joints)))
        if error <= tolerance_rad:
            print(f"initial arm alignment reached; max joint error={error:.5f} rad")
            return
        # Re-send slowly in case the first target was received during mode transition.
        robot.move_j(first_joints.tolist())
        time.sleep(0.10)
    raise RuntimeError(f"initial arm alignment timed out; max joint error={error:.5f} rad")


def execute_replay(args: argparse.Namespace, trajectory: ReplayTrajectory) -> None:
    reject_competing_nero_driver()
    confirmation = input(
        "Real Nero and gripper will move. Clear the workspace, hold E-stop, then type REPLAY: "
    )
    if confirmation != "REPLAY":
        raise RuntimeError("confirmation did not match; no hardware connection was opened")

    import pyAgxArm

    robot = pyAgxArm.AgxArmFactory.create_arm(create_nero_arm_config(pyAgxArm, args.interface))
    robot.connect()
    try:
        current = read_current_joints(robot)
        first = trajectory.joints_rad[0]
        print(f"current-to-first max joint delta: {float(np.max(np.abs(current - first))):.5f} rad")
        enable_arm(robot)
        gripper = robot.init_effector("agx_gripper")

        robot.set_joint_limits_enabled(True)
        robot.set_speed_percent(args.align_speed_percent)
        robot.set_motion_mode("j")
        robot.set_auto_set_motion_mode_enabled(False)
        align_to_first_frame(
            robot,
            gripper,
            first,
            float(trajectory.gripper_width_m[0]),
            args.gripper_force_n,
            args.align_tolerance_rad,
            args.align_timeout_s,
        )

        input("At the first frame. Press Enter to start the 30 Hz replay...")
        robot.set_speed_percent(args.speed_percent)
        start = time.monotonic()
        for frame, offset_s in enumerate(trajectory.times_s):
            deadline = start + float(offset_s)
            delay = deadline - time.monotonic()
            if delay > 0.0:
                time.sleep(delay)
            elif -delay > args.max_lag_s:
                raise RuntimeError(f"replay fell {-delay:.3f} s behind at frame {frame}; aborting")
            robot.move_j(trajectory.joints_rad[frame].tolist())
            gripper.move_gripper_m(
                value=float(trajectory.gripper_width_m[frame]),
                force=args.gripper_force_n,
            )
        print("replay complete; robot is holding the final move_j target")
    except KeyboardInterrupt:
        print("\nreplay interrupted; no more targets will be sent", file=sys.stderr)
        raise
    finally:
        # Do not disable the arm: disabling a loaded arm can make it drop.
        robot.disconnect()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", nargs="?", type=Path, default=DEFAULT_EPISODE)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--execute", action="store_true", help="connect to can0 and move hardware")
    parser.add_argument("--interface", default="can0")
    parser.add_argument("--speed-percent", type=int, default=100)
    parser.add_argument("--align-speed-percent", type=int, default=10)
    parser.add_argument("--align-tolerance-rad", type=float, default=0.05)
    parser.add_argument("--align-timeout-s", type=float, default=20.0)
    parser.add_argument("--gripper-force-n", type=float, default=1.0)
    parser.add_argument("--max-joint-step-rad", type=float, default=0.20)
    parser.add_argument("--max-lag-s", type=float, default=0.10)
    args = parser.parse_args()
    if not math.isfinite(args.fps) or args.fps <= 0.0:
        parser.error("--fps must be finite and positive")
    if not 0 <= args.speed_percent <= 100 or not 0 <= args.align_speed_percent <= 100:
        parser.error("speed percentages must be in [0, 100]")
    if args.gripper_force_n <= 0.0 or not math.isfinite(args.gripper_force_n):
        parser.error("--gripper-force-n must be finite and positive")
    return args


def main() -> int:
    args = parse_args()
    path = resolve_mcap(args.episode)
    trajectory = align_actions_at_rate(path, args.fps)
    validate_trajectory(trajectory, args.max_joint_step_rad)
    print_summary(path, trajectory, args.fps)
    if not args.execute:
        print("dry run only; pass --execute for interactive real-hardware replay")
        return 0
    execute_replay(args, trajectory)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
