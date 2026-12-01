"""WebSocket transport parser tests."""

from __future__ import annotations

import struct

import numpy as np
import pytest
from rollio_policy_client import SensorObservation, TypedStateObservation
from rollio_policy_client.transports.websocket import (
    KIND_SENSOR_FRAME,
    KIND_TYPED_STATE,
    TYPED_STATE_BITSET1024,
    TYPED_STATE_FIXED_STRING64,
    TYPED_STATE_VECTOR,
    WebsocketTransport,
)


def _sensor_frame(payload: bytes | None = None) -> bytes:
    name = b"paxini/tactile_left"
    values = np.arange(25 * 6, dtype="<f4")
    payload = values.tobytes() if payload is None else payload
    buf = bytearray()
    buf.append(KIND_SENSOR_FRAME)
    buf.extend(struct.pack("<H", len(name)))
    buf.extend(name)
    buf.extend(struct.pack("<IBB", 1, 0, 2))
    buf.extend(b"\x00\x00")
    buf.extend(struct.pack("<QQQ", 11, 22, 33))
    buf.extend(struct.pack("<6I", 25, 6, 0, 0, 0, 0))
    buf.extend(struct.pack("<I", len(payload)))
    buf.extend(payload)
    return bytes(buf)


def _typed_state_frame() -> bytes:
    name = b"door"
    fields = [b"angle_deg", b"lock_position"]
    values = [45.5, 0.25]
    buf = bytearray()
    buf.append(KIND_TYPED_STATE)
    buf.extend(struct.pack("<H", len(name)))
    buf.extend(name)
    buf.append(TYPED_STATE_VECTOR)
    buf.extend(struct.pack("<QQ", 11, 22))
    buf.extend(struct.pack("<H", len(fields)))
    for field in fields:
        buf.extend(struct.pack("<H", len(field)))
        buf.extend(field)
    buf.extend(struct.pack("<I", len(values)))
    for value in values:
        buf.extend(struct.pack("<d", value))
    return bytes(buf)


def _typed_string_frame() -> bytes:
    name = b"door_handle_lock"
    value = b"lock-7"
    buf = bytearray()
    buf.append(KIND_TYPED_STATE)
    buf.extend(struct.pack("<H", len(name)))
    buf.extend(name)
    buf.append(TYPED_STATE_FIXED_STRING64)
    buf.extend(struct.pack("<QQ", 111, 222))
    buf.extend(struct.pack("<H", len(value)))
    buf.extend(value)
    return bytes(buf)


def _typed_bitset_frame() -> bytes:
    name = b"switch"
    bits = bytes([0b00000101])
    buf = bytearray()
    buf.append(KIND_TYPED_STATE)
    buf.extend(struct.pack("<H", len(name)))
    buf.extend(name)
    buf.append(TYPED_STATE_BITSET1024)
    buf.extend(struct.pack("<QQ", 333, 444))
    buf.extend(struct.pack("<?HHH", True, 10, 3, len(bits)))
    buf.extend(bits)
    return bytes(buf)


def test_websocket_parses_typed_state_frame():
    transport = WebsocketTransport(None, None)  # type: ignore[arg-type]

    obs = transport._parse_binary(_typed_state_frame())

    assert isinstance(obs, TypedStateObservation)
    assert obs.name == "door"
    assert obs.payload_type == "vector"
    assert obs.fields == ("angle_deg", "lock_position")
    assert obs.values == [45.5, 0.25]
    assert obs.obs_ts_us == 11
    assert obs.recv_ts_us == 22


def test_websocket_parses_fixed_string_typed_state_frame():
    transport = WebsocketTransport(None, None)  # type: ignore[arg-type]

    obs = transport._parse_binary(_typed_string_frame())

    assert isinstance(obs, TypedStateObservation)
    assert obs.name == "door_handle_lock"
    assert obs.payload_type == "fixed_string64"
    assert obs.values == []
    assert obs.data == {"value": "lock-7"}
    assert obs.obs_ts_us == 111
    assert obs.recv_ts_us == 222


def test_websocket_parses_bitset_typed_state_frame():
    transport = WebsocketTransport(None, None)  # type: ignore[arg-type]

    obs = transport._parse_binary(_typed_bitset_frame())

    assert isinstance(obs, TypedStateObservation)
    assert obs.name == "switch"
    assert obs.payload_type == "bitset1024"
    assert obs.values == []
    assert obs.data == {
        "ok": True,
        "start_address": 10,
        "count": 3,
        "bits": [True, False, True],
    }
    assert obs.obs_ts_us == 333
    assert obs.recv_ts_us == 444


def test_websocket_preserves_sensor_tensor_header_and_payload():
    transport = WebsocketTransport(None, None)  # type: ignore[arg-type]

    obs = transport._parse_binary(_sensor_frame())

    assert isinstance(obs, SensorObservation)
    assert obs.name == "paxini/tactile_left"
    assert obs.sensor_kind == "tactile_point_cloud2"
    assert obs.dtype == "float32"
    assert obs.shape == (25, 6)
    assert obs.sample_index == 33
    assert obs.obs_ts_us == 11
    assert obs.recv_ts_us == 22
    np.testing.assert_array_equal(np.frombuffer(obs.payload, dtype="<f4"), np.arange(150))


def test_websocket_rejects_short_sensor_payload():
    frame = _sensor_frame(b"\x00\x00")
    declared_length_offset = len(frame) - 2 - 4
    malformed = bytearray(frame)
    struct.pack_into("<I", malformed, declared_length_offset, 4)
    transport = WebsocketTransport(None, None)  # type: ignore[arg-type]

    with pytest.raises(ValueError, match="short sensor payload"):
        transport._parse_binary(bytes(malformed))
