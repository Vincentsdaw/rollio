from collections.abc import AsyncGenerator
from typing import Protocol

from .types import EvaluationRequest, EvaluatorVerdict, FaultKind, Mode, Observation, RTCEvent


class ReviewBackend(Protocol):
    def evaluate(self, request: EvaluationRequest) -> EvaluatorVerdict: ...


class PhysicalToolProtocol(Protocol):
    def run(self, mode: Mode) -> AsyncGenerator[RTCEvent, None]: ...
    def request_stop(self) -> None: ...


class HandoffControllerProtocol(Protocol):
    def confirm(self, observation: Observation) -> bool: ...


class SceneGraphProtocol(Protocol):
    def apply_confirmed_execution(self, task: str, result: EvaluatorVerdict) -> None: ...
    def block(self, reason: str, fault: FaultKind | None = None) -> None: ...
