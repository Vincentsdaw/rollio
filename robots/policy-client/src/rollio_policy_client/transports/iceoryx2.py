"""Iceoryx2 transport - direct shared-memory access using the local
``iceoryx2`` Python wheel built from the vendored submodule.

Subscribes to ``{bus_root}/manifest`` to discover topics, then opens
observation subscribers and action publishers on the topics named in the
manifest. No Rust-side daemon ever touches the message plane.
"""

from __future__ import annotations

import asyncio
import ctypes
import time
from collections.abc import AsyncIterator

from ..manifest import Manifest, ManifestObservation, ManifestPublishState
from ..observation import (
    CameraObservation,
    Observation,
    RobotStateObservation,
    SensorObservation,
    TypedStateObservation,
)
from ..types import (
    ENCODED_PACKET_KIND_END_OF_STREAM,
    ENCODED_PACKET_KIND_PACKET,
    SENSOR_DTYPE_BY_CODE,
    SENSOR_KIND_BY_CODE,
    EncodedPacketHeader,
    SensorFrameHeader,
    payload_type_for_state_kind,
    payload_type_for_typed_state,
    read_state_values,
    read_typed_state_data,
    read_typed_state_values,
    write_state_payload,
)
from . import Transport

MANIFEST_SUBSCRIBER_BUFFER = 1
MANIFEST_HISTORY_SIZE = 1
MANIFEST_MAX_PUBLISHERS = 16
MANIFEST_MAX_SUBSCRIBERS = 16
MANIFEST_MAX_NODES = 16
MANIFEST_MAX_PAYLOAD = 64 * 1024
RECORDING_PACKET_BUFFER = 1024
SAMPLE_BUFFER = 256
SAMPLE_MAX_PUBLISHERS = 4
SAMPLE_MAX_SUBSCRIBERS = 4
SAMPLE_MAX_NODES = 8


class Iceoryx2Transport(Transport):
    def __init__(
        self,
        node,
        manifest: Manifest,
        observation_subs: list,
        action_pubs: dict,
        poll_interval_s: float,
    ) -> None:
        self._node = node
        self.manifest = manifest
        self._observation_subs = observation_subs  # list[(ManifestObservation, subscriber)]
        self._action_pubs = action_pubs  # dict[(channel, state_kind), (publisher, state_meta)]
        self._poll_interval_s = poll_interval_s
        self._keyframed_cams: set = set()

    @classmethod
    async def connect(
        cls,
        bus_root: str,
        *,
        manifest_timeout_s: float = 5.0,
        poll_interval_s: float = 0.001,
    ) -> Iceoryx2Transport:
        import iceoryx2 as iox2

        node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)

        # 1) Open the manifest topic and wait for one sample.
        manifest_topic = f"{bus_root}/manifest"
        manifest_service = (
            node.service_builder(iox2.ServiceName.new(manifest_topic))
            .publish_subscribe(iox2.Slice[ctypes.c_uint8])
            .subscriber_max_buffer_size(MANIFEST_SUBSCRIBER_BUFFER)
            .history_size(MANIFEST_HISTORY_SIZE)
            .max_publishers(MANIFEST_MAX_PUBLISHERS)
            .max_subscribers(MANIFEST_MAX_SUBSCRIBERS)
            .max_nodes(MANIFEST_MAX_NODES)
            .open_or_create()
        )
        manifest_sub = manifest_service.subscriber_builder().create()

        manifest = None
        deadline = time.monotonic() + manifest_timeout_s
        while time.monotonic() < deadline:
            sample = manifest_sub.receive()
            if sample is not None:
                buf = bytes(bytearray(sample.payload()[i] for i in range(sample.payload().len())))
                manifest = Manifest.from_json(buf)
                break
            await asyncio.sleep(0.05)
        if manifest is None:
            raise RuntimeError(
                f"timed out waiting for manifest on {manifest_topic!r} after {manifest_timeout_s}s"
            )

        # 2) Open observation subscribers per manifest entry.
        observation_subs = []
        for obs in manifest.observations:
            sub = _open_observation_subscriber(node, obs)
            observation_subs.append((obs, sub))

        # 3) Open action publishers per channel x state.
        action_pubs: dict = {}
        for ch in manifest.channels:
            for state in ch.publish_states:
                pub = _open_action_publisher(node, state)
                action_pubs[(ch.channel_type, state.state_kind)] = (pub, state)

        return cls(node, manifest, observation_subs, action_pubs, poll_interval_s)

    async def observations(self) -> AsyncIterator[Observation]:
        def recv_ts_us() -> int:
            return int(time.time() * 1_000_000)

        while True:
            yielded = False
            for obs_meta, sub in self._observation_subs:
                sample = sub.receive()
                if sample is None:
                    continue
                ev = self._sample_to_observation(obs_meta, sample, recv_ts_us())
                if ev is not None:
                    yielded = True
                    yield ev
            if not yielded:
                await asyncio.sleep(self._poll_interval_s)

    def _sample_to_observation(
        self,
        obs_meta: ManifestObservation,
        sample,
        recv_ts_us: int,
    ):
        name = f"{obs_meta.device}/{obs_meta.channel_type}"
        if obs_meta.kind == "camera":
            header = sample.user_header().contents  # EncodedPacketHeader
            if int(header.kind) != ENCODED_PACKET_KIND_PACKET:
                if int(header.kind) == ENCODED_PACKET_KIND_END_OF_STREAM:
                    self._keyframed_cams.discard(name)
                return None
            payload_view = sample.payload()
            n = int(header.payload_len) if header.payload_len else len(payload_view)
            payload = bytes(payload_view[:n])
            is_kf = bool(header.flags & 0x01)
            if name not in self._keyframed_cams:
                if not is_kf:
                    return None
                self._keyframed_cams.add(name)
            return CameraObservation(
                name=name,
                pixel_format=int(header.pixel_format),
                is_keyframe=is_kf,
                width=int(header.width),
                height=int(header.height),
                obs_ts_us=int(header.source_timestamp_us),
                recv_ts_us=recv_ts_us,
                payload=payload,
                local_recv_ts_us=recv_ts_us,
            )
        if obs_meta.kind == "typed_state":
            payload = sample.payload().contents
            payload_type = obs_meta.payload_type or ""
            values = read_typed_state_values(payload, payload_type)
            data = read_typed_state_data(payload, payload_type)
            obs_ts_us = int(getattr(payload, "timestamp_us", recv_ts_us))
            return TypedStateObservation(
                name=obs_meta.name or "",
                payload_type=payload_type,
                values=values,
                fields=obs_meta.fields,
                obs_ts_us=obs_ts_us,
                recv_ts_us=recv_ts_us,
                local_recv_ts_us=recv_ts_us,
                data=data,
            )
        if obs_meta.kind == "sensor":
            header = sample.user_header().contents
            ndim = int(header.ndim)
            if not 1 <= ndim <= len(header.shape):
                raise ValueError(f"invalid sensor ndim: {ndim}")
            shape = tuple(int(header.shape[index]) for index in range(ndim))
            expected_kind = obs_meta.sensor_kind or ""
            actual_kind = SENSOR_KIND_BY_CODE.get(int(header.sensor_kind))
            if actual_kind != expected_kind:
                raise ValueError(
                    f"sensor kind mismatch for {name!r}: manifest={expected_kind!r}, "
                    f"header={actual_kind!r}"
                )
            dtype = SENSOR_DTYPE_BY_CODE.get(int(header.dtype))
            if dtype is None:
                raise ValueError(f"unknown sensor dtype code: {int(header.dtype)}")
            payload_view = sample.payload()
            payload = bytes(payload_view[: len(payload_view)])
            return SensorObservation(
                name=name,
                sensor_kind=actual_kind,
                dtype=dtype,
                shape=shape,
                sample_index=int(header.sample_index),
                obs_ts_us=int(header.timestamp_us),
                recv_ts_us=recv_ts_us,
                payload=payload,
                local_recv_ts_us=recv_ts_us,
            )
        # robot_state
        payload = sample.payload().contents
        values = read_state_values(payload)
        return RobotStateObservation(
            name=name,
            state_kind=obs_meta.state_kind or "",
            obs_ts_us=int(payload.timestamp_us),
            recv_ts_us=recv_ts_us,
            values=values,
            local_recv_ts_us=recv_ts_us,
        )

    async def publish_action(
        self,
        channel: str,
        state_kind: str,
        values,
        *,
        observation_recv_ts_us=None,
    ) -> None:
        try:
            publisher, _state = self._action_pubs[(channel, state_kind)]
        except KeyError as e:
            raise KeyError(
                f"no action publisher for channel={channel!r} state_kind={state_kind!r}"
            ) from e
        sample = publisher.loan_uninit()
        payload_cls = payload_type_for_state_kind(state_kind)
        payload = payload_cls()
        write_state_payload(payload, values, int(time.time() * 1_000_000))
        sample = sample.write_payload(payload)
        sample.send()
        _ = observation_recv_ts_us  # not echoed on this transport

    async def close(self) -> None:
        # iceoryx2 ports get reclaimed when garbage-collected; no explicit
        # close needed in the current Python binding.
        return None


def _open_observation_subscriber(node, obs: ManifestObservation):
    import iceoryx2 as iox2

    name = iox2.ServiceName.new(obs.topic)
    if obs.kind == "camera":
        service = (
            node.service_builder(name)
            .publish_subscribe(iox2.Slice[ctypes.c_uint8])
            .user_header(EncodedPacketHeader)
            .enable_safe_overflow(False)
            .subscriber_max_buffer_size(RECORDING_PACKET_BUFFER)
            .max_publishers(16)
            .max_subscribers(16)
            .max_nodes(16)
            .open_or_create()
        )
    elif obs.kind == "sensor":
        service = (
            node.service_builder(name)
            .publish_subscribe(iox2.Slice[ctypes.c_uint8])
            .user_header(SensorFrameHeader)
            .subscriber_max_buffer_size(SAMPLE_BUFFER)
            .history_size(SAMPLE_BUFFER)
            .max_publishers(SAMPLE_MAX_PUBLISHERS)
            .max_subscribers(SAMPLE_MAX_SUBSCRIBERS)
            .max_nodes(SAMPLE_MAX_NODES)
            .open_or_create()
        )
    elif obs.kind == "typed_state":
        payload_cls = payload_type_for_typed_state(obs.payload_type or "")
        service = (
            node.service_builder(name)
            .publish_subscribe(payload_cls)
            .subscriber_max_buffer_size(1024)
            .history_size(1024)
            .max_publishers(16)
            .max_subscribers(16)
            .max_nodes(16)
            .open_or_create()
        )
    else:
        payload_cls = payload_type_for_state_kind(obs.state_kind or "")
        service = (
            node.service_builder(name)
            .publish_subscribe(payload_cls)
            .subscriber_max_buffer_size(1024)
            .history_size(1024)
            .max_publishers(16)
            .max_subscribers(16)
            .max_nodes(16)
            .open_or_create()
        )
    return service.subscriber_builder().create()


def _open_action_publisher(node, state: ManifestPublishState):
    import iceoryx2 as iox2

    name = iox2.ServiceName.new(state.topic)
    payload_cls = payload_type_for_state_kind(state.state_kind)
    service = (
        node.service_builder(name)
        .publish_subscribe(payload_cls)
        .subscriber_max_buffer_size(1024)
        .history_size(1024)
        .max_publishers(16)
        .max_subscribers(16)
        .max_nodes(16)
        .open_or_create()
    )
    return service.publisher_builder().create()
