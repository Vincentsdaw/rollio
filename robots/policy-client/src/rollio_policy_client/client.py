"""Unified ``Client`` API."""

from __future__ import annotations

import asyncio
import math
import time
from collections.abc import AsyncIterator, Callable, Sequence
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
from dataclasses import dataclass, field
from typing import Literal

import numpy as np

from .decoder import H264Decoder
from .manifest import Manifest, ManifestActionTarget
from .observation import (
    CameraObservation,
    ImageInput,
    Observation,
    ObservationInput,
    ObservationSnapshot,
    RobotInput,
    RobotStateObservation,
    SensorInput,
    SensorObservation,
    TypedStateInput,
    TypedStateObservation,
)
from .transports import Transport
from .types import SENSOR_DTYPE_BY_CODE


def _wall_time_us() -> int:
    return int(time.time() * 1_000_000)


def _robot_key(obs: RobotInput) -> str:
    return f"{obs.name}/{obs.state_kind}"


def _typed_state_data(
    fields: tuple[str, ...],
    values: list[float],
    data: dict | None = None,
) -> dict:
    if data is not None:
        return dict(data)
    if len(fields) == len(values):
        return {field: value for field, value in zip(fields, values, strict=True)}
    return {"values": list(values)}


def _percentile(sorted_samples: list[float], percentile: float) -> float:
    if not sorted_samples:
        return 0.0
    index = max(0, math.ceil(len(sorted_samples) * percentile) - 1)
    index = min(index, len(sorted_samples) - 1)
    return sorted_samples[index]


@dataclass
class _LatencyReporter:
    period_s: float
    next_report_s: float = field(default_factory=time.monotonic)
    transmission_ms: list[float] = field(default_factory=list)
    overall_ms: list[float] = field(default_factory=list)

    def __post_init__(self) -> None:
        if self.period_s <= 0.0:
            raise ValueError("latency_report_period_s must be positive")
        self.next_report_s += self.period_s

    def record_transmission(self, value_ms: float) -> None:
        self.transmission_ms.append(value_ms)
        self.maybe_report()

    def record_overall(self, value_ms: float) -> None:
        self.overall_ms.append(value_ms)
        self.maybe_report()

    def maybe_report(self) -> None:
        now = time.monotonic()
        if now < self.next_report_s:
            return
        self.next_report_s = now + self.period_s
        print(
            "latency: "
            f"transmission={self._format(self.transmission_ms)} "
            f"overall={self._format(self.overall_ms)}"
        )
        self.transmission_ms.clear()
        self.overall_ms.clear()

    @staticmethod
    def _format(samples: list[float]) -> str:
        if not samples:
            return "n=0"
        ordered = sorted(samples)
        return (
            f"n={len(ordered)} "
            f"min={ordered[0]:.1f}ms "
            f"p50={_percentile(ordered, 0.50):.1f}ms "
            f"p95={_percentile(ordered, 0.95):.1f}ms "
            f"max={ordered[-1]:.1f}ms"
        )


def _source_oldest_obs_ts_us(
    source: ObservationInput | ObservationSnapshot | None,
) -> int | None:
    if source is None:
        return None
    if isinstance(source, ObservationSnapshot):
        return source.oldest_obs_ts_us
    return source.obs_ts_us


class Client:
    """Algorithm-side client for rollio-device-cmd / rollio-device-cmd-native.

    Construct via :meth:`Client.connect`, which selects the transport.
    """

    def __init__(
        self,
        transport: Transport,
        *,
        report_latency: bool = False,
        latency_report_period_s: float = 2.0,
    ) -> None:
        self._transport = transport
        self._decoders: dict[str, H264Decoder] = {}
        self._latency_reporter = (
            _LatencyReporter(latency_report_period_s) if report_latency else None
        )
        # H.264 decode (libavcodec) is CPU-bound and would block the asyncio
        # event loop if run inline, stalling action publishing in bursts. Run
        # it on a single worker thread: PyAV releases the GIL during decode so
        # the loop stays responsive, and one worker keeps the stateful per-camera
        # decoders fed in packet order.
        self._decode_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="rollio-h264")

    @property
    def manifest(self) -> Manifest:
        return self._transport.manifest

    @property
    def action_targets(self) -> tuple[ManifestActionTarget, ...]:
        return self.manifest.action_targets

    @classmethod
    async def connect(
        cls,
        transport: Literal["websocket", "iceoryx2"],
        *,
        url: str | None = None,
        bus_root: str | None = None,
        manifest_timeout_s: float = 5.0,
        poll_interval_s: float = 0.001,
        report_latency: bool = False,
        latency_report_period_s: float = 2.0,
    ) -> Client:
        """Connect using the named transport.

        ``transport="websocket"`` requires ``url=ws://host:port`` (cmd device).
        ``transport="iceoryx2"`` requires ``bus_root=<device bus_root>`` (cmd-native).
        """
        if transport == "websocket":
            if not url:
                raise ValueError("websocket transport requires url=")
            from .transports.websocket import WebsocketTransport

            t = await WebsocketTransport.connect(url)
        elif transport == "iceoryx2":
            if not bus_root:
                raise ValueError("iceoryx2 transport requires bus_root=")
            from .transports.iceoryx2 import Iceoryx2Transport

            t = await Iceoryx2Transport.connect(
                bus_root,
                manifest_timeout_s=manifest_timeout_s,
                poll_interval_s=poll_interval_s,
            )
        else:
            raise ValueError(f"unknown transport: {transport!r}")
        return cls(
            t,
            report_latency=report_latency,
            latency_report_period_s=latency_report_period_s,
        )

    @classmethod
    def connect_sync(
        cls,
        transport: Literal["websocket", "iceoryx2"],
        *,
        url: str | None = None,
        bus_root: str | None = None,
        manifest_timeout_s: float = 5.0,
        poll_interval_s: float = 0.001,
        report_latency: bool = False,
        latency_report_period_s: float = 2.0,
    ) -> SyncClient:
        """Connect from synchronous code and return a blocking client wrapper."""
        return SyncClient.connect(
            transport,
            url=url,
            bus_root=bus_root,
            manifest_timeout_s=manifest_timeout_s,
            poll_interval_s=poll_interval_s,
            report_latency=report_latency,
            latency_report_period_s=latency_report_period_s,
        )

    def observations(self) -> AsyncIterator[Observation]:
        """Async iterator over raw transport observations.

        Algorithm code should prefer :meth:`obs`, which yields SDK-level
        ``RobotInput`` and ``ImageInput`` objects.
        """
        return self._transport.observations()

    async def obs(
        self,
        *,
        decode_images: bool = True,
    ) -> AsyncIterator[ObservationInput]:
        """Yield high-level policy inputs whenever any observation topic updates."""
        loop = asyncio.get_running_loop()
        async for raw in self._transport.observations():
            yield await self._input_from_raw(raw, decode_images=decode_images, loop=loop)

    async def snapshot(
        self,
        *,
        hz: float = 4.0,
        decode_images: bool = True,
    ) -> AsyncIterator[ObservationSnapshot]:
        """Yield latest-per-topic policy snapshots aligned to ``hz`` ticks."""
        if hz <= 0.0:
            raise ValueError("snapshot hz must be positive")

        robots: dict[str, RobotInput] = {}
        images: dict[str, ImageInput] = {}
        states: dict[str, TypedStateInput] = {}
        sensors: dict[str, SensorInput] = {}
        first_observation = asyncio.Event()

        async def consume() -> None:
            async for item in self.obs(decode_images=decode_images):
                if isinstance(item, RobotInput):
                    robots[_robot_key(item)] = item
                elif isinstance(item, ImageInput):
                    images[item.name] = item
                elif isinstance(item, SensorInput):
                    sensors[item.name] = item
                else:
                    states[item.name] = item
                first_observation.set()

        consume_task = asyncio.create_task(consume())
        interval_s = 1.0 / hz
        try:
            await first_observation.wait()
            next_tick = time.monotonic() + interval_s
            while True:
                delay = next_tick - time.monotonic()
                if delay > 0.0:
                    await asyncio.sleep(delay)
                tick_ts_us = _wall_time_us()
                yield ObservationSnapshot.from_latest(
                    robots,
                    images,
                    states,
                    sensors,
                    tick_ts_us=tick_ts_us,
                )
                next_tick += interval_s
                now = time.monotonic()
                if next_tick < now:
                    missed = int((now - next_tick) / interval_s) + 1
                    next_tick += missed * interval_s
        finally:
            consume_task.cancel()
            with suppress(asyncio.CancelledError):
                await consume_task

    async def run_actions(
        self,
        policy: Callable[[ObservationSnapshot, ManifestActionTarget, float], Sequence[float]],
        *,
        hz: float,
        decode_images: bool = True,
        duration: float | None = None,
        on_snapshot: Callable[[ObservationSnapshot, float], None] | None = None,
    ) -> int:
        """Drive actions at a fixed rate, decoupled from observation arrival.

        Spawns a single background consumer that folds observations into a
        rolling latest-per-topic snapshot (decode runs off the event loop), and
        publishes one action per ``action_targets`` entry every ``1/hz`` seconds
        on a drift-corrected timer that skips missed ticks -- so a transient
        stall never produces a catch-up burst of leader samples. ``policy`` maps
        the latest snapshot + target + elapsed seconds to an action vector;
        ``on_snapshot`` is an optional per-tick hook for logging. Returns the
        number of actions published.
        """
        if hz <= 0.0:
            raise ValueError("run_actions hz must be positive")

        robots: dict[str, RobotInput] = {}
        images: dict[str, ImageInput] = {}
        states: dict[str, TypedStateInput] = {}
        sensors: dict[str, SensorInput] = {}
        first_observation = asyncio.Event()

        async def consume() -> None:
            async for item in self.obs(decode_images=decode_images):
                if isinstance(item, RobotInput):
                    robots[_robot_key(item)] = item
                elif isinstance(item, ImageInput):
                    images[item.name] = item
                elif isinstance(item, SensorInput):
                    sensors[item.name] = item
                else:
                    states[item.name] = item
                first_observation.set()

        consume_task = asyncio.create_task(consume())
        interval_s = 1.0 / hz
        actions_sent = 0
        start = time.monotonic()
        try:
            await first_observation.wait()
            next_tick = time.monotonic() + interval_s
            while True:
                delay = next_tick - time.monotonic()
                if delay > 0.0:
                    await asyncio.sleep(delay)
                elapsed_s = time.monotonic() - start
                if duration is not None and elapsed_s >= duration:
                    break
                snapshot = ObservationSnapshot.from_latest(
                    robots, images, states, sensors, tick_ts_us=_wall_time_us()
                )
                if on_snapshot is not None:
                    on_snapshot(snapshot, elapsed_s)
                for target in self.action_targets:
                    await self.publish_action(
                        target,
                        values=list(policy(snapshot, target, elapsed_s)),
                        source=snapshot,
                        observation_recv_ts_us=snapshot.recv_ts_us,
                    )
                    actions_sent += 1
                next_tick += interval_s
                now = time.monotonic()
                if next_tick < now:
                    missed = int((now - next_tick) / interval_s) + 1
                    next_tick += missed * interval_s
        finally:
            consume_task.cancel()
            with suppress(asyncio.CancelledError):
                await consume_task
        return actions_sent

    async def publish_action(
        self,
        target: ManifestActionTarget | None = None,
        *,
        channel: str | None = None,
        state_kind: str | None = None,
        values: list[float],
        source: ObservationInput | ObservationSnapshot | None = None,
        observation_recv_ts_us: int | None = None,
    ) -> None:
        if target is not None:
            channel = target.channel
            state_kind = target.state_kind
        if channel is None or state_kind is None:
            raise ValueError("publish_action requires target or channel/state_kind")
        await self._transport.publish_action(
            channel,
            state_kind,
            values,
            observation_recv_ts_us=observation_recv_ts_us,
        )
        self._record_overall_latency(source)

    async def _input_from_raw(
        self,
        raw: Observation,
        *,
        decode_images: bool,
        loop: asyncio.AbstractEventLoop,
    ) -> ObservationInput:
        sdk_recv_ts_us = _wall_time_us()
        if isinstance(raw, CameraObservation):
            rgb_frame = None
            rgb_shape = None
            decode_error = None
            if decode_images:
                try:
                    frames = await loop.run_in_executor(
                        self._decode_executor, self.decode_h264, raw.name, raw.payload
                    )
                except Exception as e:
                    frames = []
                    decode_error = str(e)
                if frames:
                    rgb_frame = frames[-1]
                    rgb_shape = tuple(rgb_frame.shape)
            local_recv_ts_us = raw.local_recv_ts_us or raw.recv_ts_us
            result = ImageInput(
                name=raw.name,
                pixel_format=raw.pixel_format,
                encoded_width=raw.width,
                encoded_height=raw.height,
                is_keyframe=raw.is_keyframe,
                payload_bytes=len(raw.payload),
                rgb_frame=rgb_frame,
                rgb_shape=rgb_shape,
                obs_ts_us=raw.obs_ts_us,
                transport_recv_ts_us=raw.recv_ts_us,
                local_recv_ts_us=local_recv_ts_us,
                sdk_recv_ts_us=sdk_recv_ts_us,
                decode_error=decode_error,
            )
            self._record_transmission_latency(result)
            return result
        if isinstance(raw, RobotStateObservation):
            local_recv_ts_us = raw.local_recv_ts_us or raw.recv_ts_us
            result = RobotInput(
                name=raw.name,
                state_kind=raw.state_kind,
                values=[float(v) for v in raw.values],
                obs_ts_us=raw.obs_ts_us,
                transport_recv_ts_us=raw.recv_ts_us,
                local_recv_ts_us=local_recv_ts_us,
                sdk_recv_ts_us=sdk_recv_ts_us,
            )
            self._record_transmission_latency(result)
            return result
        if isinstance(raw, SensorObservation):
            if raw.dtype not in SENSOR_DTYPE_BY_CODE.values():
                raise ValueError(f"unknown sensor dtype: {raw.dtype!r}")
            dtype = np.dtype(raw.dtype).newbyteorder("<")
            element_count = int(np.prod(raw.shape, dtype=np.int64))
            expected_bytes = element_count * dtype.itemsize
            if len(raw.payload) != expected_bytes:
                raise ValueError(
                    f"sensor {raw.name!r} payload has {len(raw.payload)} bytes, "
                    f"expected {expected_bytes} for {raw.shape} {raw.dtype}"
                )
            values = np.frombuffer(raw.payload, dtype=dtype).reshape(raw.shape).copy()
            local_recv_ts_us = raw.local_recv_ts_us or raw.recv_ts_us
            result = SensorInput(
                name=raw.name,
                sensor_kind=raw.sensor_kind,
                dtype=raw.dtype,
                values=values,
                sample_index=raw.sample_index,
                obs_ts_us=raw.obs_ts_us,
                transport_recv_ts_us=raw.recv_ts_us,
                local_recv_ts_us=local_recv_ts_us,
                sdk_recv_ts_us=sdk_recv_ts_us,
            )
            self._record_transmission_latency(result)
            return result
        if isinstance(raw, TypedStateObservation):
            local_recv_ts_us = raw.local_recv_ts_us or raw.recv_ts_us
            values = [float(v) for v in raw.values]
            result = TypedStateInput(
                name=raw.name,
                payload_type=raw.payload_type,
                values=values,
                data=_typed_state_data(raw.fields, values, raw.data),
                obs_ts_us=raw.obs_ts_us,
                transport_recv_ts_us=raw.recv_ts_us,
                local_recv_ts_us=local_recv_ts_us,
                sdk_recv_ts_us=sdk_recv_ts_us,
            )
            self._record_transmission_latency(result)
            return result
        raise TypeError(f"unknown observation type: {type(raw)!r}")

    def _record_transmission_latency(self, obs: ObservationInput) -> None:
        if self._latency_reporter is None:
            return
        self._latency_reporter.record_transmission((obs.sdk_recv_ts_us - obs.obs_ts_us) / 1000.0)

    def _record_overall_latency(
        self,
        source: ObservationInput | ObservationSnapshot | None,
    ) -> None:
        if self._latency_reporter is None:
            return
        oldest_obs_ts_us = _source_oldest_obs_ts_us(source)
        if oldest_obs_ts_us is None:
            return
        self._latency_reporter.record_overall((_wall_time_us() - oldest_obs_ts_us) / 1000.0)

    def decode_h264(self, camera_name: str, packet: bytes):
        """Decode an H.264 access unit to RGB ndarrays via a cached PyAV decoder."""
        decoder = self._decoders.get(camera_name)
        if decoder is None:
            decoder = H264Decoder()
            self._decoders[camera_name] = decoder
        return decoder.decode(packet)

    async def close(self) -> None:
        self._decode_executor.shutdown(wait=False)
        await self._transport.close()


class SyncClient:
    """Blocking wrapper around :class:`Client` for non-asyncio users."""

    def __init__(self, client: Client, loop: asyncio.AbstractEventLoop):
        self._client = client
        self._loop = loop
        self._closed = False

    @property
    def manifest(self) -> Manifest:
        return self._client.manifest

    @property
    def action_targets(self) -> tuple[ManifestActionTarget, ...]:
        return self._client.action_targets

    @classmethod
    def connect(
        cls,
        transport: Literal["websocket", "iceoryx2"],
        *,
        url: str | None = None,
        bus_root: str | None = None,
        manifest_timeout_s: float = 5.0,
        poll_interval_s: float = 0.001,
        report_latency: bool = False,
        latency_report_period_s: float = 2.0,
    ) -> SyncClient:
        loop = asyncio.new_event_loop()
        try:
            client = loop.run_until_complete(
                Client.connect(
                    transport,
                    url=url,
                    bus_root=bus_root,
                    manifest_timeout_s=manifest_timeout_s,
                    poll_interval_s=poll_interval_s,
                    report_latency=report_latency,
                    latency_report_period_s=latency_report_period_s,
                )
            )
        except Exception:
            loop.close()
            raise
        return cls(client, loop)

    def get_snapshot(
        self,
        *,
        hz: float = 4.0,
        timeout: float = 0.01,
        decode_images: bool = True,
    ):
        """Return a normal iterator over aligned policy snapshots."""
        snapshots = self._client.snapshot(hz=hz, decode_images=decode_images)
        poll_timeout = max(timeout, 0.001)
        try:
            while not self._closed:
                task = self._loop.create_task(snapshots.__anext__())
                while not self._closed and not task.done():
                    self._loop.run_until_complete(asyncio.wait({task}, timeout=poll_timeout))
                if self._closed:
                    task.cancel()
                    self._loop.run_until_complete(asyncio.gather(task, return_exceptions=True))
                    return
                try:
                    yield task.result()
                except StopAsyncIteration:
                    return
        finally:
            self._loop.run_until_complete(snapshots.aclose())

    def publish_action(
        self,
        target: ManifestActionTarget | None = None,
        *,
        channel: str | None = None,
        state_kind: str | None = None,
        values: list[float],
        source: ObservationInput | ObservationSnapshot | None = None,
        observation_recv_ts_us: int | None = None,
    ) -> None:
        self._loop.run_until_complete(
            self._client.publish_action(
                target,
                channel=channel,
                state_kind=state_kind,
                values=values,
                source=source,
                observation_recv_ts_us=observation_recv_ts_us,
            )
        )

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._loop.run_until_complete(self._client.close())
        finally:
            self._loop.close()
