"""Common arm control interface, independent of PiPER command encoding.

FK/IK and future IPC callers provide joint trajectories through this contract.
Concrete controllers share a caller-owned backend/CAN connection. Constructing
an interface or controller must not open CAN, enable motors, or select a mode.
"""

from __future__ import annotations

import time
from abc import ABC, abstractmethod
from collections.abc import Callable, Sequence
from typing import Protocol

from .backend import MotionFeedback
from .motion import JointTrajectory, MotionError


class ArmBackend(Protocol):
    """Feedback and lifecycle actions shared by present and future controllers."""

    def read(self) -> MotionFeedback: ...

    def enable(self) -> None: ...

    def request_stop(self) -> None: ...


class MoveJBackend(ArmBackend, Protocol):
    """Position-vector commands supplied by the shared PiPER CAN adapter."""

    def send(self, positions: Sequence[float]) -> None: ...

    def select_mode(self, *, speed_percent: int = 10) -> None: ...


class JSBackend(MoveJBackend, Protocol):
    """Same position frames, with an explicit separate JS mode selection."""

    def select_js_mode(self) -> None: ...


class StopSignal(Protocol):
    def is_set(self) -> bool: ...

    def wait(self, timeout: float) -> object: ...


class ArmController(ABC):
    """Common finite/continuous contract; no concrete hardware mode is assumed.

    Per-joint MIT implementation is deferred. Its future controller can derive
    desired position/velocity from the trajectory and add its own gains/model.
    Continuous producers use follow_targets(); IPC dispatch is separate.
    """

    def __init__(self, backend: ArmBackend, *, clock: Callable[[], float] = time.monotonic):
        self._backend = backend
        self._clock = clock

    def read_feedback(self) -> MotionFeedback:
        """Read the shared adapter's fresh, healthy SI-unit feedback."""
        return self._backend.read()

    @abstractmethod
    def run(
        self, trajectory: JointTrajectory, stop: StopSignal, *, allow_enable: bool = False
    ) -> tuple[float, ...]:
        """Execute a joint trajectory and return final measured positions (rad)."""

    def follow_targets(self, limits, source, stop, *, allow_enable=False, model=None):
        """Read source(feedback) each tick; None retains its last accepted goal.

        Concrete implementations must validate targets, apply their own motion
        constraints and keep diagnostics. This default performs no backend IO.
        """
        raise MotionError("continuous target following is unavailable for this controller")
