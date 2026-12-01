"""Independent position commissioning, with preview as the default.

Like Nero's device module, this owns connection, live parameters and cleanup.
ArmController owns motion. No Rollio IPC or gripper command is handled here.
"""

import contextlib
import json
import math
import signal
import sys
import threading
import time

from . import DEFAULT_ARM_COMMAND_FREQUENCY_HZ, DEFAULT_ARM_CONTROLLER
from .backend import JointMotionBackend
from .controllers import MoveJController, create_arm_controller, describe_controller
from .controllers.move_j import PERIOD_S
from .inspection import collect_device_info
from .motion import JointLimits, JointTrajectory, LimitEntryPlan, MotionError, _number, _six
from .timing import Deadline


def validate_loop_options(frequency_hz, trace_path, execute):
    Deadline(frequency_hz, lambda: 0.0)
    if frequency_hz < 20:
        raise MotionError("position host frequency must be in 20..250 Hz")
    if trace_path is not None:
        if not execute:
            raise MotionError("--trace requires --execute")
        if trace_path.exists():
            raise MotionError("trace file already exists; choose a new path")


def _wait_feedback(backend, stop, *, clock=time.monotonic, timeout_s=2.0):
    deadline = clock() + timeout_s
    while True:
        if stop.is_set():
            raise MotionError("motion cancelled")
        try:
            return backend.read()
        except RuntimeError:
            if clock() >= deadline:
                raise
        stop.wait(PERIOD_S)


@contextlib.contextmanager
def _motion_session(interface, saved, *, gripper_stroke=None):
    """Re-query firmware/limits before either type of position command."""
    stop = threading.Event()
    handlers = {}
    backend = None
    try:
        for name in ("SIGINT", "SIGTERM", "SIGHUP"):
            signum = getattr(signal, name, None)
            if signum is not None:
                handlers[signum] = signal.signal(signum, lambda *_: stop.set())
        with contextlib.redirect_stdout(sys.stderr):
            backend = JointMotionBackend.connect(interface)
            for attempt in range(2):
                if stop.is_set():
                    raise MotionError("parameter query cancelled")
                live = collect_device_info(backend.piper, interface, timeout_s=5.0)
                try:
                    actual = JointLimits.from_report(live, interface)
                except MotionError as exc:
                    detail = "; ".join(live.get("issues", [])) or str(exc)
                    if attempt == 1:
                        raise MotionError(f"live joint parameter query failed: {detail}") from exc
                    print(
                        f"PiPER live joint parameter query incomplete; retrying once: {detail}",
                        file=sys.stderr,
                        flush=True,
                    )
                else:
                    break
        if (
            gripper_stroke is not None
            and (live.get("gripper") or {}).get("max_stroke_m") != gripper_stroke
        ):
            detail = "; ".join(live.get("issues", []))
            raise MotionError(f"live gripper stroke differs from saved report: {detail}")
        if actual != saved:
            raise MotionError(
                "live firmware/joint limits differ from saved report; inspect and review again"
            )
        yield backend, actual, stop
    finally:
        try:
            if backend is not None:
                with contextlib.redirect_stdout(sys.stderr):
                    backend.close()
        finally:
            for signum, handler in handlers.items():
                signal.signal(signum, handler)


def execute_trajectory(
    backend,
    trajectory,
    stop,
    *,
    allow_enable=False,
    clock=time.monotonic,
    frequency_hz=DEFAULT_ARM_COMMAND_FREQUENCY_HZ,
    diagnostics=None,
    trace_path=None,
    controller_mode=DEFAULT_ARM_CONTROLLER,
):
    """Compatible entry point; controller behaviour lives in ArmController."""
    details = describe_controller(controller_mode)
    controller = create_arm_controller(
        backend, mode=controller_mode, clock=clock, frequency_hz=frequency_hz
    )
    # Exclusive creation prevents accidentally replacing an earlier field log.
    with (
        trace_path.open("x", encoding="utf-8")
        if trace_path is not None
        else contextlib.nullcontext()
    ) as trace:
        outcome = "failed"
        try:
            final = controller.run(trajectory, stop, allow_enable=allow_enable)
            outcome = "completed"
            return final
        finally:
            if diagnostics is not None:
                diagnostics.update(controller.diagnostics.describe())
            if trace is not None:
                json.dump(
                    {
                        "outcome": outcome,
                        "outcome_scope": "joint controller; Cartesian arrival is evaluated separately",
                        "interface": trajectory.limits.interface,
                        "firmware": trajectory.limits.firmware,
                        "trajectory": trajectory.describe(),
                        **details,
                        **controller.diagnostics.describe(include_samples=True),
                    },
                    trace,
                    indent=2,
                    allow_nan=False,
                )
                trace.write("\n")


def move_joints(
    interface,
    report_path,
    *,
    target_rad=None,
    offset_deg=None,
    duration_s=3.0,
    execute=False,
    enable=False,
    frequency_hz=DEFAULT_ARM_COMMAND_FREQUENCY_HZ,
    trace_path=None,
    controller_mode=DEFAULT_ARM_CONTROLLER,
) -> dict:
    """Keep ordinary trajectory start/target checks strict."""
    validate_loop_options(frequency_hz, trace_path, execute)
    details = describe_controller(controller_mode)
    saved = JointLimits.from_report(json.loads(report_path.read_text(encoding="utf-8")), interface)
    if (target_rad is None) == (offset_deg is None):
        raise MotionError("provide exactly one of target_rad or offset_deg")
    requested = _six(target_rad if target_rad is not None else offset_deg, "requested angles")
    if enable and not execute:
        raise MotionError("--enable requires --execute")
    with _motion_session(interface, saved) as (backend, actual, stop):
        state = _wait_feedback(backend, stop)
        target = (
            requested
            if target_rad is not None
            else tuple(q + math.radians(d) for q, d in zip(state.positions, requested, strict=True))
        )
        trajectory = JointTrajectory.plan(actual, state.positions, target, duration_s)
        result = {"interface": interface, "executed": False, **trajectory.describe(), **details}
        result["target_host_hz"] = frequency_hz
        if execute:
            diagnostics = {}
            with contextlib.redirect_stdout(sys.stderr):
                result["final_feedback_rad"] = execute_trajectory(
                    backend,
                    trajectory,
                    stop,
                    allow_enable=enable,
                    frequency_hz=frequency_hz,
                    diagnostics=diagnostics,
                    trace_path=trace_path,
                    controller_mode=controller_mode,
                )
            result["executed"] = True
            result["control_loop"] = diagnostics
        return result


def enter_limits(interface, report_path, *, timeout_s=10.0, execute=False) -> dict:
    """Explicit first MOVE J into the reported range, never automatic homing."""
    saved = JointLimits.from_report(json.loads(report_path.read_text(encoding="utf-8")), interface)
    timeout = _number(timeout_s, "timeout_s", positive=True)
    if not 1 <= timeout <= 30:
        raise MotionError("limit-entry timeout must be in 1..30 seconds")
    with _motion_session(interface, saved) as (backend, actual, stop):
        state = _wait_feedback(backend, stop)
        plan = LimitEntryPlan.plan(actual, state.positions, timeout)
        issues = []
        if not all(state.enabled):
            issues.append("six enabled motors required; run check-enable --execute first")
        if not state.can_joint_mode:
            issues.append("CAN MOVE J required; run check-enable --execute first")
        result = {
            "interface": interface,
            "executed": False,
            "ready": not issues,
            "readiness_issues": issues,
            **plan.describe(),
        }
        if execute:
            if issues:
                raise MotionError("limit entry blocked: " + "; ".join(issues))
            with contextlib.redirect_stdout(sys.stderr):
                final = MoveJController(backend).enter_limits(plan, stop)
            actual.check(final, "final feedback")
            result.update(
                executed=True,
                final_feedback_rad=final,
                final_feedback_deg=[math.degrees(q) for q in final],
            )
        return result
