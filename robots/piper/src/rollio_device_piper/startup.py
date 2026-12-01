"""Nero-style startup: software enable, select mode, then use live feedback.

No manual home or STANDBY prerequisite. PiPER uses CAN MOVE J rather than
Nero's MIT mode. This module sends no position target or hardware-teach
command; leaving hardware teach is a separate field operation.
"""

import contextlib
import math
import signal
import sys
import threading
import time

from .backend import JointMotionBackend
from .motion import MotionError

PERIOD_S = 0.02


def _snapshot(state):
    return {
        "positions_rad": list(state.positions),
        "positions_deg": [math.degrees(q) for q in state.positions],
        "enabled": list(state.enabled),
        "standby": state.standby,
        "controller_reports_target_reached": state.at_rest,
        "ctrl_mode": state.ctrl_mode,
        "mode_feed": state.mode_feed,
        "motion_status": state.motion_status,
    }


def check_enable(
    backend,
    stop,
    *,
    execute=False,
    clock=time.monotonic,
    allow_enable=True,
    observe_s=1.0,
):
    """Preview or perform normal startup, following Nero's enable/mode order.

    Fresh healthy feedback is supplied by backend.read(). Measured angles
    remain observations, including nonzero and out-of-command-range values.
    The controller's target-reached bit is reported, not used as proof of
    physical stillness. Position drift is diagnostic, not a startup gate,
    matching Nero's enable -> select mode sequence.
    """
    initial = backend.read()
    issues = []
    if not all(initial.enabled) and not allow_enable:
        issues.append("motors are disabled; --enable with --execute is required to enable them")
    result = {
        "executed": False,
        "ready": not issues,
        "readiness_issues": issues,
        "before": _snapshot(initial),
        "position_target_sent": False,
        "planned_actions": (["enable_six_arm_motors"] if not all(initial.enabled) else [])
        + ["select_CAN_MOVE_J", "verify_feedback"],
    }
    if not execute:
        return result
    if issues:
        raise MotionError("startup blocked: " + "; ".join(issues))

    touched = False
    try:
        if stop.is_set():
            raise MotionError("startup cancelled")
        started = clock()
        enable_deadline = started + 2.0
        next_enable = started
        attempts = 0
        mode_selected = False
        mode_deadline = None
        confirmed_at = None
        max_drift = 0.0
        while True:
            if stop.is_set():
                raise MotionError("startup cancelled")
            state = backend.read()
            now = clock()
            drift = max(abs(a - b) for a, b in zip(state.positions, initial.positions, strict=True))
            max_drift = max(max_drift, drift)
            if not all(state.enabled):
                if mode_selected:
                    raise MotionError("motor enable feedback was lost after enabling")
                if now >= enable_deadline:
                    raise MotionError("motors did not all report enabled within 2 seconds")
                if attempts < 10 and now >= next_enable:
                    touched = True
                    backend.enable()
                    attempts += 1
                    next_enable = now + 0.1
            elif not mode_selected:
                # Same order as Nero's agx_backend.enable_robot(): enable first,
                # then select the platform's control mode. No pose is commanded.
                touched = True
                backend.select_mode()
                mode_selected = True
                mode_deadline = now + 2.0
            elif state.can_joint_mode:
                if confirmed_at is None:
                    confirmed_at = now
                if now - confirmed_at >= observe_s:
                    result.update(
                        executed=True,
                        after=_snapshot(state),
                        enable_attempts=attempts,
                        max_drift_deg=math.degrees(max_drift),
                        observed_enabled_s=now - confirmed_at,
                    )
                    return result
            elif confirmed_at is not None:
                raise MotionError("CAN MOVE J mode changed after startup")
            elif now >= mode_deadline:
                raise MotionError("timed out waiting for CAN MOVE J feedback")
            stop.wait(PERIOD_S)
    except BaseException as exc:
        if touched:
            try:
                backend.request_stop()
            except Exception as stop_exc:
                raise MotionError(
                    f"{exc}; stop request failed: {stop_exc}; use the physical emergency stop"
                ) from exc
            raise MotionError(f"{exc}; stop requested; verify the arm before continuing") from exc
        raise


def run_enable_check(interface: str, *, execute=False):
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
            deadline = time.monotonic() + 2.0
            while True:
                if stop.is_set():
                    raise MotionError("startup cancelled")
                try:
                    backend.read()
                    break
                except RuntimeError:
                    if time.monotonic() >= deadline:
                        raise
                stop.wait(PERIOD_S)
            return {"interface": interface, **check_enable(backend, stop, execute=execute)}
    finally:
        try:
            if backend is not None:
                with contextlib.redirect_stdout(sys.stderr):
                    backend.close()
        finally:
            for signum, handler in handlers.items():
                signal.signal(signum, handler)
