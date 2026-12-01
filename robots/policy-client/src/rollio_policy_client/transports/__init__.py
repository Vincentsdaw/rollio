"""Abstract transport interface used by ``Client``."""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import AsyncIterator

from ..manifest import Manifest
from ..observation import Observation


class Transport(ABC):
    """One transport binding (WebSocket or iceoryx2)."""

    manifest: Manifest

    @abstractmethod
    async def observations(self) -> AsyncIterator[Observation]:
        """Yield observations until the transport closes."""

    @abstractmethod
    async def publish_action(
        self,
        channel: str,
        state_kind: str,
        values: list[float],
        *,
        observation_recv_ts_us: int | None = None,
    ) -> None:
        """Send one action to the cmd device."""

    @abstractmethod
    async def close(self) -> None:
        """Cleanly tear down the transport."""
