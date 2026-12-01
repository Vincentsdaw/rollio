"""Shared demo action helpers for policy-client examples."""

from __future__ import annotations

import math

from rollio_policy_client import ManifestActionTarget, ObservationSnapshot

# G2T parallel gripper limits (see airbot_g2t_keyboard.py).
GRIPPER_CLOSED_M = 0.0
GRIPPER_OPEN_M = 0.080
GRIPPER_TOGGLE_INTERVAL_S = 1.0

_PARALLEL_STATE_KINDS = frozenset(
    ("parallel_position", "parallel_velocity", "parallel_effort"),
)
_POSE_STATE_KINDS = frozenset(
    ("end_effector_pose", "end_effector_twist", "end_effector_wrench"),
)

# AIRBOT Play end-effector pose at all-zero joint positions (the home pose).
# Pose7 layout: [x, y, z, qx, qy, qz, qw] (w-last quaternion).
HOME_EE_POSE = [0.29, 0.0, 0.29, 0.0, 0.0, 0.0, 1.0]

# Cartesian sine sweep about the home pose.
POSE_SINE_AMPLITUDE_M = 0.05
POSE_SINE_PERIOD_S = 4.0

# Yaw (rotation about the base z axis) sine sweep amplitude in radians.
YAW_SINE_AMPLITUDE_RAD = math.pi / 6.0

# Pose7 translation axis name -> index ([x, y, z, qx, qy, qz, qw]).
POSE_AXIS_INDEX = {"x": 0, "y": 1, "z": 2}

# Base rotation name -> rotation axis index (roll=x, pitch=y, yaw=z).
POSE_ROTATION_AXIS_INDEX = {"roll": 0, "pitch": 1, "yaw": 2}


def is_gripper_target(target: ManifestActionTarget) -> bool:
    return target.state_kind in _PARALLEL_STATE_KINDS


def is_pose_target(target: ManifestActionTarget) -> bool:
    return target.state_kind in _POSE_STATE_KINDS


def gripper_toggle_position(
    elapsed_s: float,
    *,
    closed_m: float = GRIPPER_CLOSED_M,
    open_m: float = GRIPPER_OPEN_M,
    interval_s: float = GRIPPER_TOGGLE_INTERVAL_S,
) -> float:
    """Alternate closed/open every ``interval_s`` seconds."""
    return open_m if int(elapsed_s / interval_s) % 2 else closed_m


def arm_joint0_sine(elapsed_s: float, period_s: float = 4.0) -> float:
    return (math.pi / 6.0) * math.sin(2 * math.pi * elapsed_s / period_s)


def pose_axis_sine_trajectory(
    elapsed_s: float,
    *,
    axis: int = 2,
    home: list[float] = HOME_EE_POSE,
    amplitude_m: float = POSE_SINE_AMPLITUDE_M,
    period_s: float = POSE_SINE_PERIOD_S,
) -> list[float]:
    """End-effector pose that oscillates along one cartesian axis about home.

    ``axis`` indexes the Pose7 translation (0=x, 1=y, 2=z). Every component
    except ``axis`` stays pinned at ``home``; the chosen axis follows
    ``home[axis] + amplitude_m * sin(2*pi*t/period_s)`` -- a straight-line move
    driven by a sine in time.
    """
    values = list(home)
    values[axis] = home[axis] + amplitude_m * math.sin(2.0 * math.pi * elapsed_s / period_s)
    return values


def pose_z_sine_trajectory(
    elapsed_s: float,
    *,
    home: list[float] = HOME_EE_POSE,
    amplitude_m: float = POSE_SINE_AMPLITUDE_M,
    period_s: float = POSE_SINE_PERIOD_S,
) -> list[float]:
    """Backwards-compatible z-axis wrapper of :func:`pose_axis_sine_trajectory`."""
    return pose_axis_sine_trajectory(
        elapsed_s,
        axis=2,
        home=home,
        amplitude_m=amplitude_m,
        period_s=period_s,
    )


def quat_multiply(
    a: tuple[float, float, float, float],
    b: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    """Hamilton product of two ``(qx, qy, qz, qw)`` quaternions (a * b)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def pose_rotation_sine_trajectory(
    elapsed_s: float,
    *,
    rot_axis: int = 2,
    home: list[float] = HOME_EE_POSE,
    amplitude_rad: float = YAW_SINE_AMPLITUDE_RAD,
    period_s: float = POSE_SINE_PERIOD_S,
) -> list[float]:
    """End-effector pose that rotates about a base axis with a sine angle.

    ``rot_axis`` selects the base rotation axis (0=x roll, 1=y pitch, 2=z yaw).
    Position stays pinned at ``home``; a rotation of
    ``amplitude_rad * sin(2*pi*t/period_s)`` about that base axis is applied on
    top of the home orientation (pre-multiplied, so it is a world-frame rotation).
    """
    values = list(home)
    angle = amplitude_rad * math.sin(2.0 * math.pi * elapsed_s / period_s)
    half = angle / 2.0
    vec = [0.0, 0.0, 0.0]
    vec[rot_axis] = math.sin(half)
    rot_q = (vec[0], vec[1], vec[2], math.cos(half))
    home_q = (home[3], home[4], home[5], home[6])
    values[3], values[4], values[5], values[6] = quat_multiply(rot_q, home_q)
    return values


def pose_yaw_sine_trajectory(
    elapsed_s: float,
    *,
    home: list[float] = HOME_EE_POSE,
    amplitude_rad: float = YAW_SINE_AMPLITUDE_RAD,
    period_s: float = POSE_SINE_PERIOD_S,
) -> list[float]:
    """Yaw (base-z) wrapper of :func:`pose_rotation_sine_trajectory`."""
    return pose_rotation_sine_trajectory(
        elapsed_s,
        rot_axis=2,
        home=home,
        amplitude_rad=amplitude_rad,
        period_s=period_s,
    )


def seed_values_from_snapshot(
    snapshot: ObservationSnapshot | None,
    target: ManifestActionTarget,
) -> list[float]:
    values = [0.0] * max(target.value_len, 1)
    if snapshot is None:
        return values
    for robot in snapshot.robots.values():
        if robot.state_kind == target.state_kind:
            n = min(len(values), len(robot.values))
            values[:n] = robot.values[:n]
            break
    return values


def demo_action_values(
    snapshot: ObservationSnapshot | None,
    target: ManifestActionTarget,
    elapsed_s: float,
    *,
    joint0_value: float | None = None,
) -> list[float]:
    """Build action vector: gripper toggles open/closed; arm uses ``joint0_value``."""
    if is_gripper_target(target):
        values = [0.0] * max(target.value_len, 1)
        values[0] = gripper_toggle_position(elapsed_s)
        return values

    values = seed_values_from_snapshot(snapshot, target)
    if is_pose_target(target):
        # Perturb x only; keep orientation from the seed (observed pose or identity).
        values[0] += arm_joint0_sine(elapsed_s) if joint0_value is None else joint0_value
        return values

    values[0] = arm_joint0_sine(elapsed_s) if joint0_value is None else joint0_value
    return values
