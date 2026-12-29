import json
import math
import os
from pathlib import Path
from threading import Event

from ..core.types import FaultKind, RTCEvent, RuntimeFaultError


class GracefulStop:
    def __init__(self):
        self.requested = Event()

    def request_stop(self):
        self.requested.set()


def classify_fault(row: dict) -> FaultKind | None:
    text = (
        " ".join(str(row.get(k, "")) for k in ("event", "error", "reason", "hold_reason", "fault"))
        .lower()
        .replace("_", "")
        .replace(" ", "")
    )
    for kind, markers in (
        (FaultKind.CLOCK_JUMP, ("clockjump", "clockdiscontinuity", "timestampregression")),
        (FaultKind.CAN_FAULT, ("canfault", "canerror", "busoff", "bus-off")),
        (FaultKind.TRACKING_HOLD, ("trackinghold", "trackingerror")),
        (
            FaultKind.STALE_FEEDBACK,
            (
                "stalefeedback",
                "staleobservation",
                "250ms",
                "observationtimeout",
                "waitingforrolliostreams",
            ),
        ),
        (
            FaultKind.OPERATOR_STOP,
            ("operatorstop", "keyboardinterrupt", "cancellederror", "sigint", "estop"),
        ),
    ):
        if any(marker in text for marker in markers):
            return kind
    for key in ("cam_age_ms", "skew_ms", "feedback_age_ms"):
        if key in row and (row[key] is None or not 0 <= row[key] <= 250):
            return FaultKind.STALE_FEEDBACK
    if row.get("error") or row.get("fault") or row["event"] in ("fault", "error"):
        return FaultKind.RUNTIME
    return None


class RTCEventWatcher:
    """One run per file. Do not consume an incomplete line or silently follow rotation."""

    def __init__(
        self,
        path: Path,
        threshold_mm: tuple[float, float] = (85.0, 85.0),
        *,
        lag_hold_timeout_s: float = 1.0,
        max_rejections: int = 3,
    ):
        if (
            not math.isfinite(lag_hold_timeout_s)
            or lag_hold_timeout_s <= 0
            or type(max_rejections) is not int
            or max_rejections < 0
        ):
            raise ValueError("invalid RTC protection limits")
        self.lag_hold_timeout_s = lag_hold_timeout_s
        self.max_rejections = max_rejections
        self.hold_since = None
        self.rejections = 0
        self.path = path
        self.threshold_mm = threshold_mm
        self.offset = 0
        self.identity = None
        self.first_tick = None
        self.last_ts = None
        self.previous = None
        self.contact_ticks = [0, 0]
        self.contact_seen = set()
        self.previous_cmd = None
        self.released = set()
        self.adaptive = False

    def poll(self) -> list[RTCEvent]:
        result = []
        with self.path.open("rb") as f:
            st = os.fstat(f.fileno())
            identity = (st.st_dev, st.st_ino)
            if self.identity not in (None, identity) or st.st_size < self.offset:
                raise RuntimeFaultError(FaultKind.RUNTIME)
            self.identity = identity
            f.seek(self.offset)
            while (line := f.readline()).endswith(b"\n"):
                try:
                    result.extend(self.feed(json.loads(line)))
                except (ValueError, TypeError, IndexError, KeyError, AttributeError) as exc:
                    raise RuntimeFaultError(FaultKind.RUNTIME) from exc
                self.offset = f.tell()
        return result

    def feed(self, row: dict) -> list[RTCEvent]:
        name, ts = row["event"], row["ts"]
        if not math.isfinite(ts) or (self.last_ts is not None and ts < self.last_ts):
            return [RTCEvent(name, fault=FaultKind.CLOCK_JUMP)]
        self.last_ts = ts
        if name == "start":
            self.adaptive = row.get("args", {}).get("rtc_adaptive", False)
        if self.first_tick is None and ("cmd" in row or name == "tick"):
            self.first_tick = ts
        elapsed = ts - self.first_tick if self.first_tick is not None else 0.0
        fault = classify_fault(row)
        # Only a new control sample clears a hold. Dispatch/chunk rows may
        # be interleaved with consecutive hold samples.
        if name == "lag_hold" or row.get("hold_reason") == "lag_hold":
            if self.hold_since is None:
                self.hold_since = ts
            if ts - self.hold_since >= self.lag_hold_timeout_s:
                fault = fault or FaultKind.TRACKING_HOLD
            name = "lag_hold"
        elif "cmd" in row or name in (
            "tick",
            "endpoint_hold",
            "release_hold",
            "sync_hold",
            "sync_follow",
        ):
            self.hold_since = None
        if name == "rtc_rejected":
            self.rejections += 1
            if self.rejections > self.max_rejections:
                fault = fault or FaultKind.RUNTIME
        if name == "rtc_dispatch" and row.get("reason") == "confirm_close":
            name = "confirm_close"
        if fault or name in (
            "release_detected",
            "confirm_close",
            "stop",
            "rtc_rejected",
            "lag_hold",
        ):
            return [RTCEvent(name, elapsed, fault)]
        events = []
        if name == "tick" and not self.adaptive and "cmd" in row:
            state = row["state"]
            if len(state) != 14 or not all(map(math.isfinite, state)):
                return [RTCEvent(name, elapsed, FaultKind.STALE_FEEDBACK)]
            widths = tuple(v * 1000 for v in state[6::7])
            # Reconstruct events in legacy non-adaptive recordings with a 100 mm stroke.
            # This is a read-only log annotation, independent of the policy client.
            for i, side in enumerate(("left", "right")):
                if self.previous_cmd is None:
                    break
                cmd_mm = self.previous_cmd[(6, 13)[i]] * 1000
                resisted = cmd_mm <= 10 and 12 <= widths[i] <= 85
                self.contact_ticks[i] = self.contact_ticks[i] + 1 if resisted else 0
                if self.contact_ticks[i] >= 5:
                    self.contact_seen.add(side)
                if widths[i] < 8:
                    self.contact_seen.discard(side)
                if side in self.contact_seen and min(cmd_mm, widths[i]) >= 90:
                    self.contact_seen.remove(side)
                    self.released.add(side)
                    events.append(
                        RTCEvent("release_detected", elapsed, source="feedback", side=side)
                    )
                elif side in self.released and widths[i] < self.threshold_mm[i] <= self.previous[i]:
                    self.released.remove(side)
                    events.append(RTCEvent("confirm_close", elapsed, source="feedback", side=side))
            self.previous_cmd = row["cmd"]
            self.previous = widths
        return events
