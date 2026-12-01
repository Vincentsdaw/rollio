"""Nero-style absolute deadlines and bounded, observable host-loop diagnostics.

These are host send-call measurements, never CAN acknowledgements or servo Hz.
"""

import math
from collections import deque

from . import DEFAULT_ARM_COMMAND_FREQUENCY_HZ
from .motion import MotionError, _number


class Deadline:
    """Sleep to the next deadline; skip expired slots without catch-up bursts."""

    def __init__(self, frequency_hz, clock):
        frequency = _number(frequency_hz, "frequency_hz", positive=True)
        if not 1 <= frequency <= 250:
            raise MotionError("host frequency must be in 1..250 Hz")
        self.period = 1 / frequency
        self.clock = clock
        self.next_tick = clock()
        self.missed_slots = 0

    def wait(self, stop):
        self.next_tick += self.period
        now = self.clock()
        if now > self.next_tick:
            skipped = math.floor((now - self.next_tick) / self.period) + 1
            self.missed_slots += skipped
            self.next_tick += skipped * self.period
        stop.wait(max(0.0, self.next_tick - now))


class LoopDiagnostics:
    """Bounded recent trace, with whole-run counters and rate measurements."""

    def __init__(self, frequency_hz=DEFAULT_ARM_COMMAND_FREQUENCY_HZ, *, capacity=5000):
        if type(capacity) is not int or capacity < 2:
            raise ValueError("diagnostic capacity must be an integer >= 2")
        self.frequency_hz = frequency_hz
        self.samples = deque(maxlen=capacity)
        self.count = 0
        self.first_s = self.last_s = None
        self.max_interval_s = 0.0
        self.max_tracking_error_rad = 0.0
        self.missed_slots = 0
        self._window_start = None
        self._window_count = 0
        self.rate_warning = None

    def record(self, now, measured, command, goal, previous):
        tracking = max(abs(a - b) for a, b in zip(measured, previous, strict=True))
        if self.first_s is None:
            self.first_s = now
        if self.last_s is not None:
            interval = now - self.last_s
            if interval < 0:
                raise MotionError("monotonic clock moved backwards")
            self.max_interval_s = max(self.max_interval_s, interval)
        self.last_s = now
        self.count += 1
        self.max_tracking_error_rad = max(self.max_tracking_error_rad, tracking)
        self.samples.append(
            {
                "elapsed_s": now - self.first_s,
                "measured_before_send_rad": tuple(measured),
                "previous_command_rad": tuple(previous),
                "sent_command_rad": tuple(command),
                "cached_goal_rad": tuple(goal),
                "tracking_error_to_previous_rad": tracking,
            }
        )
        self.rate_warning = None
        if self._window_start is None:
            self._window_start = now
        window = now - self._window_start
        self._window_count += 1
        if window >= 5:
            achieved = (self._window_count - 1) / window
            if achieved < 0.95 * self.frequency_hz:
                self.rate_warning = (
                    f"host send loop {achieved:.1f} Hz below target {self.frequency_hz:g} Hz; "
                    "inspect computation time, scheduling and CAN load"
                )
            self._window_start, self._window_count = now, 1

    def describe(self, *, include_samples=False):
        elapsed = 0.0 if self.count < 2 else self.last_s - self.first_s
        result = {
            "target_host_hz": self.frequency_hz,
            "achieved_host_hz": (self.count - 1) / elapsed if elapsed > 0 else None,
            "send_calls": self.count,
            "observed_span_s": elapsed,
            "max_send_interval_s": self.max_interval_s,
            "missed_deadline_slots": self.missed_slots,
            "max_tracking_error_rad": self.max_tracking_error_rad,
            "retained_samples": len(self.samples),
            "dropped_samples": self.count - len(self.samples),
            "measurement": "following-loop send calls, excluding takeover/exit hold; "
            "feedback read before send; no CAN acknowledgement",
        }
        if include_samples:
            result["samples"] = list(self.samples)
        return result
