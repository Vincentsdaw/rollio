"""Feedback gates for one live, 30 Hz PiPER water-pouring cycle."""

from __future__ import annotations

import math
from collections import deque

import numpy as np


class WaterStart:
    """Detect near-Home dithering only before the first reach of a 30 Hz cycle."""

    def __init__(self):
        self.active = True
        self.retries = 0
        self.next_tick = 120
        self.last_us = 0
        self.history = deque(maxlen=15)

    @staticmethod
    def dispatch_min(actions, delay):
        """Give a delayed left reach time to start without executing a whole chunk blind."""
        cap = min(22, len(actions) - delay - 2)
        if cap <= 8 or np.min(actions[:cap + delay + 1, [6, 13]]) < .090:
            return 0
        j2 = actions[:, 1]
        if j2[0] > math.radians(15) or np.max(j2[:35]) < math.radians(30):
            return 0
        # Keep the normal RTC schedule for immediate reaches, flat chunks,
        # and predictions that turn back toward Home.
        first = int(np.argmax(j2 >= math.radians(15)))
        end = min(first, cap)
        if end <= 8 or np.any(np.diff(j2[:end + 1]) < -math.radians(1)):
            return 0
        return end

    def retry(self, tick, phase, state, prev_cmd, robot_us):
        arms = np.r_[state[:6], state[7:13]]
        if phase != "ready" or np.max(np.abs(arms)) >= math.radians(30):
            self.active = False
        if not self.active or self.retries >= 2 or prev_cmd is None or min(robot_us) <= self.last_us:
            return False
        self.last_us = max(robot_us)
        targets = np.r_[prev_cmd[:6], prev_cmd[7:13]]
        if (min(state[6], state[13], prev_cmd[6], prev_cmd[13]) < .090
                or max(np.max(np.abs(arms)), np.max(np.abs(targets))) > math.radians(15)):
            self.history.clear()
            return False
        self.history.append((arms, targets))
        if tick < self.next_tick or len(self.history) < self.history.maxlen:
            return False
        if np.max(np.ptp(np.vstack(self.history), axis=0)) > math.radians(2.5):
            return False
        self.retries += 1
        self.next_tick = tick + 120
        self.history.clear()
        return True


class WaterCycle:
    """Recognize the demonstrated motion sequence from measured positions only."""

    START_OPEN_M = np.float32(0.099)
    RELEASE_OPEN_M = np.float32(0.090)
    STABLE_SAMPLES = 5
    STABLE_SPAN_M = 0.0005
    PHASE_SAMPLES = 3

    def __init__(self) -> None:
        self.phase = "opening"
        self.stable_after_us: int | None = None
        self._widths = deque(maxlen=self.STABLE_SAMPLES)
        self._last_robot_us = 0
        self._candidate = None
        self._count = 0

    def observe(
        self, state: np.ndarray, robot_us: list[int], camera_us: list[int],
    ) -> str | None:
        """Return a new phase once, after the caller has checked input freshness."""
        left, right = state[6], state[13]
        if self.phase == "opening" and min(left, right) < self.START_OPEN_M:
            self._widths.clear()
            self.stable_after_us = None
            return None

        # Rollio snapshots can reuse the latest values on one or more channels.
        # Only count a sample when every feedback channel has advanced.
        if min(robot_us) <= self._last_robot_us:
            return None
        self._last_robot_us = max(robot_us)
        if self.phase == "opening":
            self._widths.append((left, right))
            if (len(self._widths) < self.STABLE_SAMPLES
                    or np.ptp(self._widths, axis=0).max() > self.STABLE_SPAN_M + 1e-7):
                self.stable_after_us = None
                return None
            if self.stable_after_us is None:
                self.stable_after_us = max(self._last_robot_us, max(camera_us))
            # Require all three decoded frames to postdate the stable window.
            if min(camera_us) <= self.stable_after_us:
                return None
            self.phase = "ready"
            return self.phase

        return self._observe_motion(state, left, right)

    def _observe_motion(self, state: np.ndarray, left: float, right: float) -> str | None:
        # The cup and bottle leave residual widths around 73 and 60 mm.
        # An empty gripper closing at Home must not count as a grasp.
        cup = state[1] > math.radians(60) and 0.030 < left < 0.085
        extended = state[8] > math.radians(60)
        wrist = state[10]
        both_open = min(left, right) >= self.RELEASE_OPEN_M
        radius = max(np.abs(state[:6]).max(), np.abs(state[7:13]).max())
        candidate = None
        if self.phase == "ready":
            if cup and right >= self.RELEASE_OPEN_M:
                candidate = "cup_held"
        elif self.phase == "cup_held":
            if cup and extended and 0.030 < right < 0.085 and wrist < math.radians(-30):
                candidate = "pouring"
            elif left >= self.RELEASE_OPEN_M:
                candidate = "ready"
        elif self.phase == "pouring":
            if cup and extended and right >= self.RELEASE_OPEN_M and abs(wrist) < math.radians(25):
                candidate = "bottle_released"
            elif left >= self.RELEASE_OPEN_M:
                candidate = "ready"
        elif self.phase == "bottle_released":
            if both_open and state[1] > math.radians(60):
                candidate = "both_released"
            elif right < 0.085:
                candidate = "pouring"
        elif self.phase == "both_released":
            if both_open and radius <= 0.12:
                candidate = "complete"
            elif right < 0.085:
                candidate = "ready"
            elif left < 0.085:
                candidate = "bottle_released"

        if candidate != self._candidate:
            self._candidate, self._count = candidate, 0
        if candidate is None:
            return None
        self._count += 1
        if self._count < self.PHASE_SAMPLES:
            return None
        # Confirm the return inside 0.10 rad, allowing for the approach ramp.
        if candidate == "complete" and radius > np.float32(0.10):
            return None
        self.phase = candidate
        self._candidate, self._count = None, 0
        return self.phase
