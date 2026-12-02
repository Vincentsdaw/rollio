"""Cartesian commissioning via IK and the common J/JS arm interface.

The standalone IK solver is offline. move_pose defaults to preview, shares
one live limits/feedback session with execution, and reuses execute_trajectory
-> ArmController.run. It does not add an IPC command-following mode to run.
"""

from __future__ import annotations

import contextlib
import json
import math
import sys
from dataclasses import dataclass, replace

from . import DEFAULT_ARM_COMMAND_FREQUENCY_HZ, DEFAULT_ARM_CONTROLLER, joint_control
from .controllers import describe_controller
from .ik import POSITION_TOLERANCE_M, ROTATION_TOLERANCE_RAD, IKResult, solve
from .kinematics import BASE_FRAME, END_FRAME, MODEL_PROFILE, PiperModel, pose_error, validate_pose7
from .motion import JointLimits, JointTrajectory, MotionError, _number, _six

ARRIVAL_POSITION_M = 0.0005
ARRIVAL_ROTATION_RAD = math.radians(0.1)


def _three(values) -> tuple[float, ...]:
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        raise MotionError("offset_m must contain exactly three values in base_link (metres)")
    return tuple(_number(v, f"offset_m[{i}]") for i, v in enumerate(values))


def _request(target_pose7, offset_m):
    if (target_pose7 is None) == (offset_m is None):
        raise MotionError("provide exactly one of target_pose7 or offset_m")
    return (
        validate_pose7(target_pose7) if target_pose7 is not None else None,
        _three(offset_m) if offset_m is not None else None,
    )


def _target(model, start, target_pose7, offset_m):
    current = tuple(model.end_effector_pose7(start))
    if target_pose7 is not None:
        return current, tuple(target_pose7)
    return current, validate_pose7(
        [*(a + b for a, b in zip(current[:3], offset_m, strict=True)), *current[3:]]
    )


@dataclass(frozen=True, slots=True)
class PoseGoal:
    """Validated IK/encoded goal, independent of a finite trajectory duration."""

    start_rad: tuple[float, ...]
    target_rad: tuple[float, ...]
    start_pose7: tuple[float, ...]
    target_pose7: tuple[float, ...]
    command_pose7: tuple[float, ...]
    ik: IKResult
    command_position_error_m: float
    command_rotation_error_rad: float


@dataclass(frozen=True, slots=True)
class PosePlan:
    trajectory: JointTrajectory
    start_pose7: tuple[float, ...]
    target_pose7: tuple[float, ...]
    command_pose7: tuple[float, ...]
    ik: IKResult
    command_position_error_m: float
    command_rotation_error_rad: float

    def describe(self):
        return {
            "operation": "move_end_pose",
            "model_profile": MODEL_PROFILE,
            "base_frame": BASE_FRAME,
            "end_frame": END_FRAME,
            "pose7_order": ["x", "y", "z", "qx", "qy", "qz", "qw"],
            "translation_unit": "m",
            "planning": "joint_space_quintic_MOVE_J",
            "start_pose7": self.start_pose7,
            "requested_pose7": self.target_pose7,
            "command_pose7": self.command_pose7,
            "ik": self.ik.describe(),
            "ik_policy": "bounded_partial_with_warning",
            "partial_solution": not self.ik.converged,
            "planning_warnings": []
            if self.ik.converged
            else [
                "IK did not converge; a bounded partial joint target was accepted. "
                "The requested Cartesian goal remains unachieved."
            ],
            **self.trajectory.describe(),
            "command_position_error_m": self.command_position_error_m,
            "command_rotation_error_deg": math.degrees(self.command_rotation_error_rad),
            "arrival_position_tolerance_m": ARRIVAL_POSITION_M,
            "arrival_rotation_tolerance_deg": math.degrees(ARRIVAL_ROTATION_RAD),
            "notes": [
                "Base-frame end-pose target, gripper TCP endpoint; 133 mm along flange +Z.",
                "MOVE J follows a joint-space trajectory, not a Cartesian straight line.",
                "Limits and small offsets do not establish collision clearance.",
            ],
        }


def solve_pose_goal(
    model,
    limits,
    start,
    *,
    target_pose7=None,
    offset_m=None,
    cancelled=None,
    seed_rad=None,
):
    """Accept finite bounded partial IK like Nero; never relabel it as converged."""
    target_pose7, offset_m = _request(target_pose7, offset_m)
    measured = _six(start, "start feedback")
    current, target = _target(model, measured, target_pose7, offset_m)
    displacement, rotation = pose_error(current, target)
    seed = limits.clip(measured if seed_rad is None else seed_rad, "IK seed")
    solution = solve(model, target, q0=seed, limits=limits, cancelled=cancelled)
    # Nero keeps finite partial results and keeps its old target on malformed
    # results. Here malformed results raise before any command/cache mutation.
    # Do not silently clip an invalid command to the bounds.
    candidate = limits.check(solution.positions_rad, "IK result")
    if solution.reason == "numerical_failure":
        raise MotionError("IK numerical failure; previous target must be retained")
    candidate_pose = model.end_effector_pose7(candidate)
    candidate_error = pose_error(candidate_pose, target)
    solution = replace(
        solution, position_error_m=candidate_error[0], rotation_error_rad=candidate_error[1]
    )
    # Refuse finite partial targets that increase the combined pose residual.
    if (
        not solution.converged
        and math.hypot(*candidate_error) > math.hypot(displacement, rotation) + 1e-10
    ):
        raise MotionError("partial IK result moves away from the requested pose")
    target_rad = limits.quantize(candidate, "IK target")
    command_pose = tuple(model.end_effector_pose7(target_rad))
    position_error, rotation_error = pose_error(command_pose, target)
    verification_pose = target if solution.converged else candidate_pose
    encoded_position_error, encoded_rotation_error = pose_error(command_pose, verification_pose)
    if (
        encoded_position_error > POSITION_TOLERANCE_M
        or encoded_rotation_error > ROTATION_TOLERANCE_RAD
    ):
        raise MotionError(
            "encoded joint target failed FK pose verification; no motion target accepted"
        )
    return PoseGoal(
        measured,
        target_rad,
        current,
        target,
        command_pose,
        solution,
        position_error,
        rotation_error,
    )


def plan_pose(
    model,
    limits,
    start,
    *,
    target_pose7=None,
    offset_m=None,
    duration_s=3.0,
    cancelled=None,
    seed_rad=None,
):
    """Finite CLI motion adds a timed trajectory to the shared IK goal checks."""
    goal = solve_pose_goal(
        model,
        limits,
        start,
        target_pose7=target_pose7,
        offset_m=offset_m,
        cancelled=cancelled,
        seed_rad=seed_rad,
    )
    trajectory = JointTrajectory.plan(limits, goal.start_rad, goal.target_rad, duration_s)
    return PosePlan(
        trajectory,
        goal.start_pose7,
        goal.target_pose7,
        goal.command_pose7,
        goal.ik,
        goal.command_position_error_m,
        goal.command_rotation_error_rad,
    )


def offline_ik(report_path, seed_rad, *, target_pose7=None, offset_m=None):
    """Solve using a saved report and explicit seed; opens no CAN connection."""
    target_pose7, offset_m = _request(target_pose7, offset_m)
    report = json.loads(report_path.read_text(encoding="utf-8"))
    if not isinstance(report, dict):
        raise MotionError("limits report must be a JSON object")
    interface = report.get("interface")
    if not isinstance(interface, str) or not interface:
        raise MotionError("limits report requires an interface name")
    limits = JointLimits.from_report(report, interface)
    seed = limits.check(_six(seed_rad, "IK seed"), "IK seed")
    model = PiperModel()
    _, target = _target(model, seed, target_pose7, offset_m)
    solution = solve(model, target, q0=seed, limits=limits)
    return {
        "offline": True,
        "model_profile": MODEL_PROFILE,
        "base_frame": BASE_FRAME,
        "end_frame": END_FRAME,
        "seed_rad": seed,
        "requested_pose7": target,
        "solution_pose7": model.end_effector_pose7(solution.positions_rad),
        **solution.describe(),
        "notes": [
            "Mathematical IK only, without SDK command quantization or a motion trajectory.",
            "Use move-pose preview to plan a bounded move from current hardware feedback.",
            "Local convergence failure does not prove that no other IK branch exists.",
        ],
    }


def move_pose(
    interface,
    report_path,
    *,
    target_pose7=None,
    offset_m=None,
    duration_s=3.0,
    execute=False,
    enable=False,
    frequency_hz=DEFAULT_ARM_COMMAND_FREQUENCY_HZ,
    trace_path=None,
    controller_mode=DEFAULT_ARM_CONTROLLER,
):
    """Preview by default; execution delegates to the verified common controller."""
    joint_control.validate_loop_options(frequency_hz, trace_path, execute)
    details = describe_controller(controller_mode)
    target_pose7, offset_m = _request(target_pose7, offset_m)
    duration = _number(duration_s, "duration_s", positive=True)
    if not 0.5 <= duration <= 30:
        raise MotionError("motion duration must be in 0.5..30 seconds")
    if enable and not execute:
        raise MotionError("--enable requires --execute")
    saved = JointLimits.from_report(json.loads(report_path.read_text(encoding="utf-8")), interface)
    model = PiperModel()
    with joint_control._motion_session(interface, saved) as (backend, actual, stop):
        state = joint_control._wait_feedback(backend, stop)
        plan = plan_pose(
            model,
            actual,
            state.positions,
            target_pose7=target_pose7,
            offset_m=offset_m,
            duration_s=duration,
            cancelled=stop.is_set,
        )
        result = {"interface": interface, "executed": False, **plan.describe(), **details}
        result["planning"] = "joint_space_quintic_" + (
            "JS" if controller_mode == "js" else "MOVE_J"
        )
        result["target_host_hz"] = frequency_hz
        if execute:
            diagnostics = {}
            with contextlib.redirect_stdout(sys.stderr):
                final = joint_control.execute_trajectory(
                    backend,
                    plan.trajectory,
                    stop,
                    allow_enable=enable,
                    frequency_hz=frequency_hz,
                    diagnostics=diagnostics,
                    trace_path=trace_path,
                    controller_mode=controller_mode,
                )
            final_pose = model.end_effector_pose7(final)
            position_error, rotation_error = pose_error(final_pose, plan.target_pose7)
            reached = (
                position_error <= ARRIVAL_POSITION_M and rotation_error <= ARRIVAL_ROTATION_RAD
            )
            result.update(
                executed=True,
                final_feedback_rad=final,
                final_pose7=final_pose,
                final_position_error_m=position_error,
                final_rotation_error_deg=math.degrees(rotation_error),
                target_reached=reached,
                arrival_issues=[]
                if reached
                else ["measured FK end-pose residual exceeds the Cartesian arrival thresholds"],
            )
            result["control_loop"] = diagnostics
            if not plan.ik.converged:
                result["arrival_issues"].append(
                    "partial IK was executed; original IK convergence criteria were not met"
                )
        return result
