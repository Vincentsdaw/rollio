"""One receive-only subscriber. Consumers read an immutable latest snapshot."""

import asyncio
import sys
import time
from contextlib import suppress

import numpy as np

from ..core.rollio_paths import ensure_rollio_root
from ..core.types import CAMERAS, FaultKind, Observation, RuntimeFaultError


class RollioObserver:
    def __init__(self, url: str = "ws://127.0.0.1:9100"):
        self.url = url
        self.latest: Observation | None = None
        self.stamps = {}
        self.frames: dict[str, tuple[np.ndarray, int]] = {}
        self.ready = asyncio.Event()
        self.fault = None
        self.clock_offset = None

    def ingest(self, snapshot, now: float) -> Observation:
        offset = now - time.monotonic()
        if self.clock_offset is not None and abs(offset - self.clock_offset) > 0.25:
            raise RuntimeFaultError(FaultKind.CLOCK_JUMP)
        self.clock_offset = offset
        values = []
        stamps = {}
        images = []
        heights = []
        for side in ("left", "right"):
            for kind, n in (("joint_position", 6), ("parallel_position", 1)):
                matches = [
                    v for v in snapshot.robots.values() if side in v.name and v.state_kind == kind
                ]
                if not matches:
                    raise LookupError(kind)
                if len(matches) != 1 or len(matches[0].values) != n:
                    raise RuntimeFaultError(FaultKind.STALE_FEEDBACK)
                item = matches[0]
                stamps[side + kind] = item.obs_ts_us
                values.extend(item.values)
            poses = [
                v
                for v in snapshot.robots.values()
                if side in v.name and v.state_kind == "end_effector_pose"
            ]
            if (
                len(poses) == 1
                and len(poses[0].values) >= 3
                and 0 <= now - poses[0].obs_ts_us / 1e6 <= 0.25
            ):
                heights.append(poses[0].values[2])
        # Each H.264 decoder can emit its first frame on a different packet.
        missing = []
        for name in CAMERAS:
            image = snapshot.images.get(name + "/color", snapshot.images.get(name))
            if image is None:
                missing.append(name)
                continue
            if image.decode_error is not None:
                raise RuntimeFaultError(FaultKind.STALE_FEEDBACK)
            if image.rgb_frame is not None:
                rgb = np.array(image.rgb_frame, copy=True)
                rgb.setflags(write=False)
                self.frames[name] = (rgb, image.obs_ts_us)
            if name not in self.frames:
                missing.append(name)
                continue
            rgb, stamps[name] = self.frames[name]
            images.append(rgb)
        if missing:
            raise LookupError(missing)
        if any(t < self.stamps.get(k, 0) or t > now * 1e6 for k, t in stamps.items()):
            raise RuntimeFaultError(FaultKind.CLOCK_JUMP)
        oldest = min(stamps.values()) / 1e6
        if now - oldest > 0.25:
            raise RuntimeFaultError(FaultKind.STALE_FEEDBACK)
        self.latest = Observation(
            oldest, tuple(values), tuple(images), tuple(heights) if len(heights) == 2 else None
        )
        self.stamps = stamps
        return self.latest

    async def _consume(self):
        try:
            async for snapshot in self.client.snapshot(hz=30, decode_images=True):
                try:
                    self.ingest(snapshot, time.time())
                except LookupError as exc:
                    if self.latest is None:
                        continue
                    raise RuntimeFaultError(FaultKind.STALE_FEEDBACK) from exc
                self.ready.set()
            self.fault = FaultKind.STALE_FEEDBACK
        except RuntimeFaultError as exc:
            self.fault = exc.kind
        except Exception:
            self.fault = FaultKind.RUNTIME
        finally:
            self.ready.set()

    async def __aenter__(self):
        sdk = str(ensure_rollio_root() / "robots/policy-client/src")
        if sdk not in sys.path:
            sys.path.insert(0, sdk)
        from rollio_policy_client import Client

        self.client = await Client.connect(
            transport="websocket", url=self.url, report_latency=False
        )
        self.reader = asyncio.create_task(self._consume())
        return self

    async def __aexit__(self, *args):
        self.reader.cancel()
        with suppress(asyncio.CancelledError):
            await self.reader
        await self.client.close()

    async def read(self) -> Observation:
        try:
            await asyncio.wait_for(self.ready.wait(), 5.0)
        except TimeoutError as exc:
            raise RuntimeFaultError(FaultKind.STALE_FEEDBACK) from exc
        if self.fault:
            raise RuntimeFaultError(self.fault)
        if self.latest is None or not 0 <= time.time() - self.latest.ts <= 0.25:
            raise RuntimeFaultError(FaultKind.STALE_FEEDBACK)
        return self.latest
