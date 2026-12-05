"""Shared guarded position-trajectory engine for MOVE J and JS.

Owns timing, trajectories, continuous target cache and diagnostics. Concrete
controllers choose startup policy; no SDK connection is constructed here.
"""

from __future__ import annotations

import contextlib
import json
import math
import os
import sys
import time
from collections.abc import Callable

from .. import DEFAULT_ARM_COMMAND_FREQUENCY_HZ
from ..arm import ArmController, MoveJBackend, StopSignal
from ..motion import JointTrajectory, MotionError, _six, clamp_joint_step
from ..startup import check_enable
from ..targets import TargetCache
from ..timing import Deadline, LoopDiagnostics

# Limit-entry supervision and startup polling retain their existing cadence.
PERIOD_S = 0.02
MAX_TICK_GAP_S = 0.1
ARRIVAL_TOLERANCE_RAD = math.radians(0.5)
HOME_HOLD_S = 1.0


def _distance(a, b):
    return max(abs(x - y) for x, y in zip(a, b, strict=True))


class PositionController(ArmController):
    """Shared position loop; ordinary MOVE J startup is the baseline policy."""

    _backend: MoveJBackend

    def __init__(
        self,
        backend: MoveJBackend,
        *,
        clock: Callable[[], float] = time.monotonic,
        frequency_hz=DEFAULT_ARM_COMMAND_FREQUENCY_HZ,
    ):
        super().__init__(backend, clock=clock)
        # Explicit host-rate experiments do not alter PiPER's mode bytes.
        Deadline(frequency_hz, clock)
        if frequency_hz < 20:
            raise MotionError("position host frequency must be in 20..250 Hz")
        self.on_follow_command_sent = None
        self.on_position_command_sent = None
        self.frequency_hz = frequency_hz
        self.diagnostics = LoopDiagnostics(frequency_hz)
        self.target_cache = None
        self._commands_started = False
        self._last_sent_command = None

    def run(self, trajectory: JointTrajectory, stop: StopSignal, *, allow_enable=False):
        return self._run_with_takeover(trajectory, stop, allow_enable=allow_enable, home=False)

    def _run_with_takeover(self, trajectory, stop, *, allow_enable, home):
        self._commands_started = False
        self.diagnostics = LoopDiagnostics(self.frequency_hz)
        try:
            self._takeover(trajectory, stop, allow_enable=allow_enable)
            return self._follow(trajectory, stop, home=home)
        except BaseException as exc:
            if self._commands_started:
                self._handle_failure(trajectory, exc)
            raise

    def _takeover(self, trajectory, stop, *, allow_enable):
        self._last_sent_command = None
        initial = self._backend.read()
        self._check_trajectory_feedback(initial, trajectory, require_mode=False)
        # Share Nero-style enable -> mode selection with the field check.
        # No manual home, STANDBY or old target-arrival flag is required.
        check_enable(
            self._backend,
            stop,
            execute=True,
            clock=self._clock,
            allow_enable=allow_enable,
            observe_s=0.1,
        )
        self._commands_started = True
        state = self._backend.read()
        self._check_trajectory_feedback(state, trajectory)
        self._send_position(
            state.positions,
            trajectory.start,
            trajectory.limits,
        )

    def _follow(self, trajectory, stop, *, home=False):
        started = last_tick = self._clock()
        schedule = Deadline(self.frequency_hz, self._clock)
        last_command = self._last_sent_command
        stable_since = None
        while True:
            if stop.is_set():
                raise MotionError("motion cancelled")
            state = self._backend.read()
            now = self._clock()
            if not 0 <= now - last_tick <= MAX_TICK_GAP_S:
                raise MotionError("control loop stalled; refusing to jump ahead in trajectory")
            last_tick = now
            self._check_trajectory_feedback(state, trajectory)
            elapsed = now - started
            command = trajectory.sample(elapsed)
            last_command = self._send_record(
                state.positions,
                command,
                trajectory.target,
                last_command,
                trajectory.limits,
            )
            if home:
                # Nero completes a timed reference + hold, rather than treating
                # residual position error or a point-arrival bit as a fault.
                # Feedback/enable/mode/timing/cancellation checks above stay live.
                if elapsed >= trajectory.duration_s + HOME_HOLD_S:
                    return state.positions
                schedule.wait(stop)
                self.diagnostics.missed_slots = schedule.missed_slots
                continue
            if elapsed >= trajectory.duration_s:
                near = _distance(state.positions, trajectory.target) <= ARRIVAL_TOLERANCE_RAD
                if not near or not state.at_rest:
                    stable_since = None
                elif stable_since is None:
                    stable_since = now
                if stable_since is not None and now - stable_since >= 0.3:
                    return state.positions
                if elapsed > trajectory.duration_s + 3.0:
                    error_deg = [
                        round(math.degrees(q - t), 3)
                        for q, t in zip(state.positions, trajectory.target, strict=True)
                    ]
                    worst = max(range(6), key=lambda i: abs(error_deg[i]))
                    stable_s = now - stable_since if stable_since is not None else 0.0
                    raise MotionError(
                        "target not reached within the settling timeout: "
                        f"start_deg={[round(math.degrees(q), 3) for q in trajectory.start]}, "
                        f"feedback_minus_target_deg={error_deg}, worst=J{worst + 1}, "
                        f"tolerance_deg=0.5, stable_s={stable_s:.3f}/0.300, "
                        f"motion_status={state.motion_status}"
                    )
            schedule.wait(stop)
            self.diagnostics.missed_slots = schedule.missed_slots

    def _send_position(self, measured, command, limits, *, record=True):
        reference = measured if self._last_sent_command is None else self._last_sent_command
        reference = limits.clip(reference, "command reference")
        command = limits.clip(command, "requested command")
        command = limits.clip(clamp_joint_step(command, reference), "bounded command")
        self._backend.send(command)
        self._last_sent_command = command
        if record and self.on_position_command_sent is not None:
            self.on_position_command_sent(command)
        return command

    def _send_record(self, measured, command, goal, previous, limits):
        command = self._send_position(measured, command, limits)
        self.diagnostics.record(self._clock(), measured, command, goal, previous)
        if self.diagnostics.rate_warning:
            print(f"rollio-device-piper: {self.diagnostics.rate_warning}", file=sys.stderr)
        return command

    @staticmethod
    def _check_trajectory_feedback(state, trajectory, *, require_mode=True):
        _six(state.positions, "feedback")
        if require_mode and (not all(state.enabled) or not state.can_joint_mode):
            raise MotionError("motor enable/control mode changed during motion")

    @staticmethod
    def _check_follow_feedback(state, limits):
        _six(state.positions, "feedback")
        if not all(state.enabled) or not state.can_joint_mode:
            raise MotionError("motor enable/control mode changed during motion")

    def follow_targets(self, limits, source, stop, *, allow_enable=False, model=None):
        """Nero-style persistent goals, behind the common controller contract.

        Caller owns the source and cancellation. Invalid new targets keep the
        previous target and are reported; feedback/mode/timing faults abort.
        No automatic home, reset, power-off or host-rate change occurs.
        """
        self._commands_started = False
        self.diagnostics = LoopDiagnostics(self.frequency_hz)
        self.target_cache = None
        initial = self._backend.read()
        hold = limits.clip(initial.positions, "initial hold target")
        hold_plan = JointTrajectory.plan(limits, hold, hold)
        try:
            self._takeover(hold_plan, stop, allow_enable=allow_enable)
            cache = self.target_cache = TargetCache(
                limits, self._backend.read().positions, model=model
            )
            schedule = Deadline(self.frequency_hz, self._clock)
            previous = self._last_sent_command
            last_tick = self._clock()
            last_warning_at = -math.inf
            last_warning_revision = None
            trace_tcp = os.environ.get("ROLLIO_PIPER_TRACE_TCP") == "1"
            last_tcp_trace = -math.inf
            while not stop.is_set():
                state = self._backend.read()
                self._check_follow_feedback(state, limits)
                update = source(state)
                if stop.is_set():
                    break
                try:
                    cache.offer(update, state.positions, cancelled=stop.is_set)
                except (TypeError, ValueError, RuntimeError):
                    if stop.is_set():
                        break
                # Recheck feedback after source/IK work, before sending.
                state = self._backend.read()
                self._check_follow_feedback(state, limits)
                now = self._clock()
                # Account for source/IK computation as well as wait time.
                dt = now - last_tick
                if not 0 <= dt <= MAX_TICK_GAP_S:
                    raise MotionError("control loop stalled during continuous following")
                warning_revision = (cache.rejected_updates, cache.partial_updates)
                if (
                    cache.last_warning
                    and warning_revision != last_warning_revision
                    and now - last_warning_at >= 1
                ):
                    print(f"rollio-device-piper: {cache.last_warning}", file=sys.stderr)
                    last_warning_at = now
                    last_warning_revision = warning_revision
                if stop.is_set():
                    break
                command = cache.goal
                previous = self._send_record(state.positions, command, cache.goal, previous, limits)
                if self.on_follow_command_sent is not None:
                    self.on_follow_command_sent(previous)
                if (
                    trace_tcp
                    and update is not None
                    and cache.last_request is update
                    and cache.last_ik is not None
                    and now - last_tcp_trace >= 0.5
                ):
                    # Feedback was read before this send. All XYZ values are
                    # base-frame TCP, not flange or independently measured xyz.
                    def xyz_mm(pose):
                        return [round(1000 * x, 2) for x in pose[:3]]

                    sample = {
                        "requested_mm": xyz_mm(update.pose7),
                        "sent_fk_mm": xyz_mm(model.end_effector_pose7(previous)),
                        "feedback_fk_mm": xyz_mm(model.end_effector_pose7(state.positions)),
                        "ik_angle_error_deg": round(
                            math.degrees(cache.last_ik.rotation_error_rad), 2
                        ),
                        "sent_j1_deg": round(math.degrees(previous[0]), 3),
                        "feedback_j1_deg": round(math.degrees(state.positions[0]), 3),
                    }
                    print("PiPER TCP trace:", json.dumps(sample), file=sys.stderr)
                    last_tcp_trace = now
                last_tick = now
                schedule.wait(stop)
                self.diagnostics.missed_slots = schedule.missed_slots
            return self._backend.read().positions
        except BaseException as exc:
            if self._commands_started:
                self._handle_failure(hold_plan, exc)
            raise

    def return_home(self, limits, home, stop, *, takeover=False, allow_enable=False):
        """Return through the selected position controller, optionally acquiring J/JS first."""
        state = self._backend.read()
        if not takeover and (not all(state.enabled) or not state.can_joint_mode):
            raise MotionError("motor enable/control mode changed during motion")
        start = limits.quantize(state.positions, "home feedback", check_bounds=False)
        target = limits.quantize(home)
        # Nero's nominal three seconds, extended for this device's quintic v/a bounds.
        duration = max(
            3.0,
            *(
                max(1.875 * abs(b - a) / v, math.sqrt((10 / math.sqrt(3)) * abs(b - a) / acc))
                for a, b, v, acc in zip(
                    start, target, limits.velocity, limits.acceleration, strict=True
                )
            ),
        )
        plan = JointTrajectory.plan(limits, start, target, duration, allow_outside_start=True)
        if takeover:
            final = self._run_with_takeover(plan, stop, allow_enable=allow_enable, home=True)
            return self._home_summary(plan, final)
        self._last_sent_command = start
        try:
            final = self._follow(plan, stop, home=True)
        except BaseException as exc:
            self._handle_failure(plan, exc)
            raise
        return self._home_summary(plan, final)

    @staticmethod
    def _home_summary(plan, final):
        return {
            "target_rad": plan.target,
            "duration_s": plan.duration_s,
            "fixed_hold_s": HOME_HOLD_S,
            "completion_policy": "timed_reference_and_hold",
            "arrival_verified": False,
            "final_feedback_rad": final,
            "feedback_minus_target_deg": [
                math.degrees(q - t) for q, t in zip(final, plan.target, strict=True)
            ],
        }

    def _hold_measured_position(self, trajectory):
        # Fault handling holds measured position before the JS stop request.
        with contextlib.suppress(Exception):
            state = self._backend.read()
            if all(state.enabled) and state.can_joint_mode:
                self._send_position(
                    state.positions, state.positions, trajectory.limits, record=False
                )

    def _handle_failure(self, trajectory, exc):
        self._hold_measured_position(trajectory)
