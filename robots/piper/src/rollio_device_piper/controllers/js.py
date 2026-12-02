"""Explicit JS position following; no per-joint MIT command implementation.

Modern V3 firmware only. Establish ordinary J with a measured-position hold
first, then request the JS flag. General status cannot acknowledge that flag.
"""

from ..arm import JSBackend
from ..inspection import _version
from ..motion import JointTrajectory, MotionError
from ..timing import Deadline
from .position import MAX_TICK_GAP_S, PositionController


class JSController(PositionController):
    """Peer of MoveJController, sharing exactly the same position-loop engine.

    JS failures after its flag may have been sent request stop, never reset or
    silently switch to another controller. Normal completion leaves a supported
    last target and the selected JS mode, without disabling motors.
    """

    _backend: JSBackend

    def _takeover(self, trajectory, stop, *, allow_enable):
        self._js_mode_requested = False
        version = _version(trajectory.limits.firmware)
        if version is None or version < (1, 8, 8):
            raise MotionError("JS commissioning requires a reviewed V3 firmware >= S-V1.8-8")
        # Public dataclass construction must not bypass planner constraints.
        verified = JointTrajectory.plan(
            trajectory.limits,
            trajectory.start,
            trajectory.target,
            trajectory.duration_s,
            allow_outside_start=trajectory.allow_outside_start,
        )
        if verified != trajectory:
            raise MotionError("JS requires a validated, wire-quantized joint trajectory")
        initial = self._backend.read()
        if type(initial.status_frame_sequence) is not int:
            raise MotionError("JS requires a backend tracking individual status frames")
        # Establish the field-verified ordinary J startup and prime a near-live
        # hold before making JS active. No zero, STANDBY or reset prerequisite.
        super()._takeover(trajectory, stop, allow_enable=allow_enable)
        before = self._backend.read()
        self._check_start(before, trajectory)
        if stop.is_set():
            raise MotionError("JS startup cancelled")
        self._js_mode_requested = True
        self._backend.select_js_mode()
        after_request = self._backend.read()
        self._check_start(after_request, trajectory)
        status_sequence_after_request = after_request.status_frame_sequence
        started = last_tick = self._clock()
        schedule = Deadline(self.frequency_hz, self._clock)
        while True:
            if stop.is_set():
                raise MotionError("JS startup cancelled")
            state = self._backend.read()
            self._check_start(state, trajectory)
            now = self._clock()
            if not 0 <= now - last_tick <= MAX_TICK_GAP_S:
                raise MotionError("JS takeover loop stalled")
            last_tick = now
            # A newer 0x2A1 confirms live general status only. That frame has no
            # JS/MIT-pass-through flag; do NOT claim JS acknowledgement.
            fresh_status = (
                type(state.status_frame_sequence) is int
                and state.status_frame_sequence > status_sequence_after_request
            )
            if fresh_status and now - started >= 0.1:
                return
            if now - started >= 0.5:
                raise MotionError("no new general status frame after JS mode request")
            self._send_position(
                state.positions,
                trajectory.start,
                trajectory.limits,
            )
            schedule.wait(stop)

    def _check_start(self, state, trajectory):
        if type(state.status_frame_sequence) is not int or state.status_frame_sequence < 0:
            raise MotionError("JS requires a valid per-frame status sequence")
        self._check_trajectory_feedback(state, trajectory)

    def _handle_failure(self, trajectory, exc):
        if not getattr(self, "_js_mode_requested", False):
            return super()._handle_failure(trajectory, exc)
        try:
            self._backend.request_stop()
        except Exception as stop_exc:
            raise MotionError(
                f"{exc}; JS stop request failed: {stop_exc}; use the physical emergency stop"
            ) from exc
        raise MotionError(
            f"{exc}; JS stop requested; read status before restarting (no automatic reset)"
        ) from exc
