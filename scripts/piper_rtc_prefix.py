"""Map 30 Hz PiPER controller samples to the device-target clock used in training."""

from __future__ import annotations

import sys
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np

if __package__:
    from .piper_rtc_core import PIPER_ARM_INDICES as ARMS
    from .piper_rtc_core import PIPER_GRIPPER_INDICES as GRIPS
else:
    from piper_rtc_core import PIPER_ARM_INDICES as ARMS
    from piper_rtc_core import PIPER_GRIPPER_INDICES as GRIPS


class SentArmTargets:
    """Read the two existing PiPER training streams. Never create services or publish."""

    def __init__(self) -> None:
        # The websocket client and the driver have separate venvs. The vendored
        # iceoryx2 wheel is abi3. Do not load the driver's NumPy or SDK.
        piper = Path(__file__).resolve().parents[1] / "robots/piper"
        original = sys.path.copy()
        try:
            sys.path.append(str(piper / "src"))
            sys.path.extend(
                str(p.parent) for p in piper.glob(".venv/lib/python*/site-packages/iceoryx2")
            )
            import iceoryx2 as iox
            from rollio_device_piper.ipc.services import create_node
            from rollio_device_piper.ipc.types import JointVector15
        except ImportError as exc:
            raise RuntimeError("Aligned live RTC needs the local PiPER iceoryx2 bindings") from exc
        finally:
            sys.path[:] = original
        self.node = create_node()
        self.services = []
        self.subscribers = []
        self.latest = [None, None]
        for side in ("left", "right"):
            topic = f"piper_{side}/arm/actions/joint_position_target"
            try:
                service = (
                    self.node.service_builder(iox.ServiceName.new(topic))
                    .publish_subscribe(JointVector15)
                    .open()
                )
                self.services.append(service)
                self.subscribers.append(service.subscriber_builder().buffer_size(32).create())
            except Exception as exc:
                raise RuntimeError(
                    f"Cannot subscribe to {topic} for aligned live RTC: {exc}"
                ) from exc

    def read(self) -> tuple[np.ndarray, list[int]]:
        values = []
        stamps = []
        for index, subscriber in enumerate(self.subscribers):
            # Two client ticks can fall inside a 5 ms driver period after
            # planning jitter. Reuse the last sample only while still fresh.
            latest = self.latest[index]
            for _ in range(32):
                sample = subscriber.receive()
                if sample is None:
                    break
                payload = sample.payload().contents
                if payload.len != 6:
                    raise RuntimeError("Invalid PiPER sent joint count")
                if latest is not None and payload.timestamp_us < latest[0]:
                    raise RuntimeError("PiPER sent target timestamp regressed")
                latest = payload.timestamp_us, payload.values[:6]
            if latest is None:
                raise RuntimeError("No fresh PiPER sent arm target for aligned RTC")
            self.latest[index] = latest
            stamps.append(latest[0])
            values.extend(latest[1])
        now_us = time.time_ns() // 1000
        if not np.isfinite(values).all() or any(not 0 <= now_us - t <= 50_000 for t in stamps):
            raise RuntimeError("Stale, future or invalid PiPER sent arm target for aligned RTC")
        return np.asarray(values, dtype=np.float32), stamps


@dataclass
class ExecutionPrefix:
    """One request's mapping. Never feed the delayed history back to the arm."""

    wire: np.ndarray
    source: np.ndarray
    lead: int
    interrupted: bool = False

    def to_controller(self, actions: np.ndarray, delay: int) -> np.ndarray:
        # Device arm target [i + lead] is commanded at client tick i. The
        # grippers bypass Ruckig and keep their own original time indices.
        result = actions.copy()
        if self.lead:
            result[: -self.lead, ARMS] = actions[self.lead :, ARMS]
            result[-self.lead :, ARMS] = actions[-1, ARMS]
        committed = delay - self.lead
        # Reuse pre-filter targets here. The ordinary ramp and step limiter
        # must run exactly once on each remaining direct command.
        result[:committed, ARMS] = self.source[:committed, ARMS]
        result[:delay, GRIPS] = self.source[:delay, GRIPS]
        return result


class ArmCommandHistory:
    """Estimate the extra router delay, not the full cmd-to-encoder delay."""

    MAX_LEAD = 7

    def __init__(self, *, c2: bool) -> None:
        # Initial estimates from 30 Hz command replay through the 200 Hz router.
        self.lead = 3 if c2 else 5
        self.history: deque[np.ndarray] = deque(maxlen=self.MAX_LEAD)
        self.losses: deque[np.ndarray] = deque(maxlen=30)
        self.sent: np.ndarray | None = None

    def observe(self, sent: np.ndarray | None) -> None:
        self.sent = sent
        if sent is not None and len(self.history) == self.MAX_LEAD:
            recent = np.asarray(self.history)[::-1]
            self.losses.append(np.mean((recent - sent) ** 2, axis=1))

    def record(self, cmd: np.ndarray) -> None:
        self.history.append(cmd[list(ARMS)].copy())

    def forecast(
        self,
        source: np.ndarray,
        commands: np.ndarray,
        room: int,
        low: np.ndarray,
        high: np.ndarray,
    ) -> ExecutionPrefix:
        """Estimate device actions for the entire guidance window, including its soft tail."""
        if len(self.losses) >= 12:
            mse = np.mean(self.losses, axis=0)
            best = int(np.argmin(mse))
            # Avoid chasing noise at rest and changing the arm clock mid-request.
            if mse[best] + 1e-6 < 0.9 * mse[self.lead - 1]:
                self.lead += 1 if best + 1 > self.lead else -1
        lead = min(self.lead, len(self.history), max(0, room))
        wire = commands.copy()
        if lead:
            arm_history = np.asarray(self.history)[-lead:].copy()
            if self.sent is not None:
                # Pin row zero to the driver's actual target. Fade the residual
                # to zero at the first not-yet-issued command (row lead).
                fade = np.arange(lead, 0, -1, dtype=np.float32)[:, None] / lead
                arm_history += (self.sent - arm_history[0]) * fade
            wire[:lead, ARMS] = np.clip(arm_history, low[list(ARMS)], high[list(ARMS)])
            wire[lead:, ARMS] = commands[:-lead, ARMS]
        return ExecutionPrefix(wire, source.copy(), lead)
