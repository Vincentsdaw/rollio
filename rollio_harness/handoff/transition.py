from dataclasses import dataclass

from ..core.types import Observation, SubtaskNotReadyError


@dataclass(frozen=True)
class ManualConfirmHandoff:
    confirmed_empty_and_clear: bool = False

    def confirm(self, observation: Observation) -> bool:
        return self.confirmed_empty_and_clear is True and observation.open_grippers


class AutonomousHandoffAdapter:
    def confirm(self, observation: Observation) -> bool:
        raise SubtaskNotReadyError("PENDING calibrated handoff pose")
