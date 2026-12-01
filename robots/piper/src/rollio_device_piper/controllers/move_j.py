"""Explicit ordinary firmware-smoothed MOVE J and its limit-entry helper."""

import math

from ..arm import StopSignal
from ..motion import LimitEntryPlan, MotionError
from .position import MAX_TICK_GAP_S, PERIOD_S, PositionController, _distance


class MoveJController(PositionController):
    """Shared position loops plus the ordinary-MOVE-J-only limit-entry path."""

    def enter_limits(self, plan: LimitEntryPlan, stop: StopSignal):
        """Send one valid destination; let PiPER plan the initial outside segment.

        Ordinary trajectories still require an in-range start. Entry needs an
        already enabled CAN MOVE J arm and never enables, homes or resets it.
        On a failure after commands begin, request stop instead of inventing an
        out-of-range holding target. Stop is best effort and may remain latched.
        """
        touched = False

        def read_ready():
            state = self._backend.read()
            if not all(state.enabled) or not state.can_joint_mode:
                raise MotionError("limit entry requires six enabled motors in CAN MOVE J")
            plan.check_feedback(state.positions)
            return state

        try:
            # Validate a public plan again before allowing any position writes.
            plan.limits.quantize(plan.target, "limit-entry target")
            if stop.is_set():
                raise MotionError("limit entry cancelled")
            read_ready()
            touched = True
            self._backend.select_mode(speed_percent=plan.speed_percent)
            if stop.is_set():
                raise MotionError("limit entry cancelled")
            read_ready()
            self._backend.send(plan.target)
            started = last_tick = self._clock()
            stable_since = None
            while True:
                if stop.is_set():
                    raise MotionError("limit entry cancelled")
                state = read_ready()
                now = self._clock()
                if not 0 <= now - last_tick <= MAX_TICK_GAP_S:
                    raise MotionError("control loop stalled during limit entry")
                last_tick = now
                try:
                    plan.limits.check(state.positions, "arrival feedback")
                    inside = True
                except MotionError:
                    inside = False
                arrived = (
                    inside
                    and state.at_rest
                    and _distance(state.positions, plan.target) <= math.radians(0.1)
                )
                if arrived:
                    stable_since = now if stable_since is None else stable_since
                    if now - stable_since >= 0.3:
                        return state.positions
                else:
                    stable_since = None
                if now - started >= plan.timeout_s:
                    raise MotionError("limit-entry target not reached within timeout")
                self._backend.send(plan.target)
                stop.wait(PERIOD_S)
        except BaseException as exc:
            if touched:
                try:
                    self._backend.request_stop()
                except Exception as stop_exc:
                    raise MotionError(
                        f"{exc}; stop request failed: {stop_exc}; use the physical emergency stop"
                    ) from exc
                raise MotionError(
                    f"{exc}; stop requested; read arm status before restarting"
                ) from exc
            raise
