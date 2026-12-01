"""WebSocket transport mirroring ``robots/cmd/src/protocol.rs`` wire format."""

from __future__ import annotations

import asyncio
import json
import struct
import time
from collections.abc import AsyncIterator

from ..manifest import Manifest
from ..observation import (
    CameraObservation,
    Observation,
    RobotStateObservation,
    SensorObservation,
    TypedStateObservation,
)
from ..types import SENSOR_DTYPE_BY_CODE, SENSOR_KIND_BY_CODE
from . import Transport

KIND_CAMERA_FRAME = 0x03
KIND_ROBOT_STATE = 0x04
KIND_TYPED_STATE = 0x05
KIND_SENSOR_FRAME = 0x06

TYPED_STATE_SCALAR = 0x01
TYPED_STATE_VECTOR = 0x02
TYPED_STATE_PARALLEL_VECTOR = 0x03
TYPED_STATE_POSE = 0x04
TYPED_STATE_FIXED_STRING64 = 0x05
TYPED_STATE_BITSET1024 = 0x06

_STATE_KIND_BY_CODE: dict[int, str] = {
    0x01: "joint_position",
    0x02: "joint_velocity",
    0x03: "joint_effort",
    0x04: "end_effector_pose",
    0x05: "end_effector_twist",
    0x06: "end_effector_wrench",
    0x07: "parallel_position",
    0x08: "parallel_velocity",
    0x09: "parallel_effort",
}

_TYPED_STATE_BY_CODE: dict[int, str] = {
    TYPED_STATE_SCALAR: "scalar",
    TYPED_STATE_VECTOR: "vector",
    TYPED_STATE_PARALLEL_VECTOR: "parallel_vector",
    TYPED_STATE_POSE: "pose",
    TYPED_STATE_FIXED_STRING64: "fixed_string64",
    TYPED_STATE_BITSET1024: "bitset1024",
}


class WebsocketTransport(Transport):
    def __init__(self, ws, manifest: Manifest) -> None:
        self._ws = ws
        self.manifest = manifest
        self._keyframed_cams: set[str] = set()

    @classmethod
    async def connect(cls, url: str, *, max_size: int = 2**22) -> WebsocketTransport:
        import websockets

        ws = await websockets.connect(url, max_size=max_size)
        # First frame is the manifest JSON (text).
        hello = await asyncio.wait_for(ws.recv(), timeout=5.0)
        if not isinstance(hello, str):
            await ws.close()
            raise RuntimeError("expected text hello frame, got binary")
        manifest = Manifest.from_json(hello)
        return cls(ws, manifest)

    async def observations(self) -> AsyncIterator[Observation]:
        async for raw in self._ws:
            if not isinstance(raw, (bytes, bytearray)):
                # Ignore unexpected text frames after the hello.
                continue
            obs = self._parse_binary(bytes(raw))
            if obs is None:
                continue
            yield obs

    def _parse_binary(self, msg: bytes) -> Observation | None:
        local_recv_ts_us = int(time.time() * 1_000_000)
        kind = msg[0]
        name_len = struct.unpack_from("<H", msg, 1)[0]
        name = msg[3 : 3 + name_len].decode("utf-8")
        offset = 3 + name_len

        if kind == KIND_CAMERA_FRAME:
            pixel_format = msg[offset]
            flags = msg[offset + 1]
            offset += 2
            width, height = struct.unpack_from("<II", msg, offset)
            offset += 8
            obs_ts_us, server_recv_ts_us = struct.unpack_from("<QQ", msg, offset)
            offset += 16
            (payload_len,) = struct.unpack_from("<I", msg, offset)
            offset += 4
            payload = msg[offset : offset + payload_len]

            is_keyframe = bool(flags & 0x01)
            # Drop pre-keyframe deltas per camera so application-side decoders
            # don't see garbage on connect.
            if name not in self._keyframed_cams:
                if not is_keyframe:
                    return None
                self._keyframed_cams.add(name)
            return CameraObservation(
                name=name,
                pixel_format=pixel_format,
                is_keyframe=is_keyframe,
                width=width,
                height=height,
                obs_ts_us=obs_ts_us,
                recv_ts_us=server_recv_ts_us,
                payload=payload,
                local_recv_ts_us=local_recv_ts_us,
            )

        if kind == KIND_ROBOT_STATE:
            state_kind_code = msg[offset]
            offset += 1
            obs_ts_us, server_recv_ts_us = struct.unpack_from("<QQ", msg, offset)
            offset += 16
            (value_len,) = struct.unpack_from("<I", msg, offset)
            offset += 4
            values = list(struct.unpack_from(f"<{value_len}d", msg, offset))
            state_kind = _STATE_KIND_BY_CODE.get(state_kind_code, f"unknown({state_kind_code})")
            return RobotStateObservation(
                name=name,
                state_kind=state_kind,
                obs_ts_us=obs_ts_us,
                recv_ts_us=server_recv_ts_us,
                values=values,
                local_recv_ts_us=local_recv_ts_us,
            )

        if kind == KIND_SENSOR_FRAME:
            sensor_kind_code, dtype_code, ndim = struct.unpack_from("<IBB", msg, offset)
            offset += 8  # includes two reserved bytes
            obs_ts_us, server_recv_ts_us, sample_index = struct.unpack_from("<QQQ", msg, offset)
            offset += 24
            full_shape = struct.unpack_from("<6I", msg, offset)
            offset += 24
            if not 1 <= ndim <= len(full_shape):
                raise ValueError(f"invalid sensor ndim: {ndim}")
            shape = tuple(int(dim) for dim in full_shape[:ndim])
            if any(dim <= 0 for dim in shape):
                raise ValueError(f"invalid sensor shape: {shape}")
            (payload_len,) = struct.unpack_from("<I", msg, offset)
            offset += 4
            payload = msg[offset : offset + payload_len]
            if len(payload) != payload_len:
                raise ValueError(
                    f"short sensor payload for {name!r}: expected {payload_len}, got {len(payload)}"
                )
            try:
                sensor_kind = SENSOR_KIND_BY_CODE[sensor_kind_code]
                dtype = SENSOR_DTYPE_BY_CODE[dtype_code]
            except KeyError as error:
                raise ValueError(f"unknown sensor header code: {error.args[0]}") from error
            return SensorObservation(
                name=name,
                sensor_kind=sensor_kind,
                dtype=dtype,
                shape=shape,
                sample_index=sample_index,
                obs_ts_us=obs_ts_us,
                recv_ts_us=server_recv_ts_us,
                payload=payload,
                local_recv_ts_us=local_recv_ts_us,
            )

        if kind == KIND_TYPED_STATE:
            payload_type_code = msg[offset]
            offset += 1
            obs_ts_us, server_recv_ts_us = struct.unpack_from("<QQ", msg, offset)
            offset += 16
            payload_type = _TYPED_STATE_BY_CODE.get(
                payload_type_code, f"unknown({payload_type_code})"
            )
            if payload_type_code == TYPED_STATE_FIXED_STRING64:
                (value_len,) = struct.unpack_from("<H", msg, offset)
                offset += 2
                value = msg[offset : offset + value_len].decode("utf-8", errors="replace")
                return TypedStateObservation(
                    name=name,
                    payload_type=payload_type,
                    values=[],
                    fields=(),
                    obs_ts_us=obs_ts_us,
                    recv_ts_us=server_recv_ts_us,
                    local_recv_ts_us=local_recv_ts_us,
                    data={"value": value},
                )
            if payload_type_code == TYPED_STATE_BITSET1024:
                ok, start_address, count, byte_len = struct.unpack_from("<?HHH", msg, offset)
                offset += 7
                packed = msg[offset : offset + byte_len]
                bits = [
                    bool((packed[i >> 3] >> (i & 7)) & 1)
                    for i in range(min(count, len(packed) * 8))
                ]
                return TypedStateObservation(
                    name=name,
                    payload_type=payload_type,
                    values=[],
                    fields=(),
                    obs_ts_us=obs_ts_us,
                    recv_ts_us=server_recv_ts_us,
                    local_recv_ts_us=local_recv_ts_us,
                    data={
                        "ok": bool(ok),
                        "start_address": int(start_address),
                        "count": int(count),
                        "bits": bits,
                    },
                )
            (field_count,) = struct.unpack_from("<H", msg, offset)
            offset += 2
            fields = []
            for _ in range(field_count):
                (field_len,) = struct.unpack_from("<H", msg, offset)
                offset += 2
                fields.append(msg[offset : offset + field_len].decode("utf-8"))
                offset += field_len
            (value_len,) = struct.unpack_from("<I", msg, offset)
            offset += 4
            values = list(struct.unpack_from(f"<{value_len}d", msg, offset))
            return TypedStateObservation(
                name=name,
                payload_type=payload_type,
                values=values,
                fields=tuple(fields),
                obs_ts_us=obs_ts_us,
                recv_ts_us=server_recv_ts_us,
                local_recv_ts_us=local_recv_ts_us,
            )

        return None

    async def publish_action(
        self,
        channel: str,
        state_kind: str,
        values: list[float],
        *,
        observation_recv_ts_us: int | None = None,
    ) -> None:
        payload: dict = {
            "type": "action",
            "channel": channel,
            "state_kind": state_kind,
            "values": values,
        }
        if observation_recv_ts_us is not None:
            payload["observation_recv_ts_us"] = observation_recv_ts_us
        await self._ws.send(json.dumps(payload))

    async def close(self) -> None:
        await self._ws.close()
