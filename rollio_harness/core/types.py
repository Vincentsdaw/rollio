from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
from typing import Literal

import numpy as np

ARRANGE = "arrange_book_and_cup"
POUR = "pour_water_into_cup"
CAMERAS = ("third_person", "wrist_left", "wrist_right")
Mode = Literal["prepare", "dry", "shadow", "live"]
Phase = Literal["PRE_CHECK", "arrange_verify", "evaluate_run", "pour_verify"]


class FaultKind(StrEnum):
    OPERATOR_STOP = "OperatorStop"
    CLOCK_JUMP = "ClockJump"
    STALE_FEEDBACK = "StaleFeedback"
    TRACKING_HOLD = "TrackingHold"
    CAN_FAULT = "CanFault"
    RUNTIME = "RuntimeFault"


class RuntimeFaultError(Exception):
    def __init__(self, kind: FaultKind):
        self.kind = kind
        super().__init__(kind.value)


class SubtaskNotReadyError(RuntimeError):
    pass


class Verdict(StrEnum):
    SUCCESS = "success"
    IN_PROGRESS = "in_progress"
    FAILURE = "failure"
    UNKNOWN = "insufficient_evidence"


class Status(StrEnum):
    BLOCKED = "SUBTASK_NOT_READY"
    REVIEW = "REVIEW_REQUIRED"
    FAULT = "FAULT_LOCKED"
    DRY = "DRY_RUN_ONLY"
    SHADOW = "SHADOW_ONLY"


@dataclass(frozen=True)
class Observation:
    ts: float
    state: tuple[float, ...]
    images: tuple[np.ndarray, np.ndarray, np.ndarray] = field(repr=False)
    ee_z_m: tuple[float, float] | None = None

    def __post_init__(self):
        if (
            len(self.state) != 14
            or not np.isfinite((*self.state, self.ts)).all()
            or any(not 0 <= x <= 0.11 for x in self.state[6::7])
        ):
            raise ValueError("invalid joint/gripper state")
        if self.ee_z_m is not None and (
            len(self.ee_z_m) != 2 or not np.isfinite(self.ee_z_m).all()
        ):
            raise ValueError("invalid EE height")
        if len(self.images) != 3 or any(
            a.shape != (480, 640, 3) or a.dtype != np.uint8 for a in self.images
        ):
            raise ValueError("expected three 640x480 RGB images")

    @property
    def open_grippers(self) -> bool:
        return min(self.state[6::7]) >= 0.085


@dataclass(frozen=True)
class EvaluationRequest:
    phase: Phase
    observation: Observation


@dataclass(frozen=True)
class EvaluatorVerdict:
    verdict: Verdict
    reason: str
    evidence: tuple[str, ...] = ()
    score: float = 0.0


@dataclass(frozen=True)
class RTCEvent:
    name: str
    elapsed_s: float = 0.0
    fault: FaultKind | None = None
    source: Literal["native", "feedback", "mock"] = "native"
    side: str | None = None


@dataclass(frozen=True)
class DecisionResult:
    status: Status
    reason: str
    fault: FaultKind | None = None
    calls: tuple[str, ...] = ()
    early_stop: bool = False
