from collections.abc import AsyncGenerator

from ..core.types import Mode, RTCEvent, SubtaskNotReadyError


class StubPhysicalTool:
    def run(self, mode: Mode) -> AsyncGenerator[RTCEvent, None]:
        if mode != "prepare":
            raise SubtaskNotReadyError("PENDING pour training and handoff")
        return self._plan()

    async def _plan(self):
        yield RTCEvent("SUBTASK_NOT_READY", source="mock")

    def request_stop(self):
        pass
