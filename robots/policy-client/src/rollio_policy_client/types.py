"""ctypes mirrors of ``rollio_types::messages`` payloads used over iceoryx2.

Each class's ``type_name()`` MUST exactly match the Rust ``#[type_name(...)]``
attribute. iceoryx2 compares these on ``open_or_create`` and rejects opens
where the operator's Python layout doesn't match the publisher's Rust layout.

These types are ``#[repr(C)]`` on the Rust side, so the default platform
alignment that ``ctypes.Structure`` uses on Linux x86_64 / aarch64 matches.
"""

from __future__ import annotations

import ctypes

MAX_DOF = 15
MAX_PARALLEL = 2
BITSET_STATE1024_BITS = 1024
BITSET_STATE1024_BYTES = BITSET_STATE1024_BITS // 8
SENSOR_FRAME_MAX_DIMS = 6

SENSOR_DTYPE_BY_CODE = {
    0: "float32",
    1: "float64",
    2: "int32",
    3: "uint32",
    4: "int16",
    5: "uint16",
    6: "int8",
    7: "uint8",
}
SENSOR_KIND_BY_CODE = {
    0: "imu_accel_gyro",
    1: "tactile_point_cloud2",
}


class JointVector15(ctypes.Structure):
    """Mirror of ``rollio_types::messages::JointVector15``."""

    _fields_ = [
        ("timestamp_us", ctypes.c_uint64),
        ("len", ctypes.c_uint32),
        # 4 bytes of implicit pad inserted by ctypes to 8-align the array.
        ("values", ctypes.c_double * MAX_DOF),
    ]

    @staticmethod
    def type_name() -> str:
        return "JointVector15"


class Pose7(ctypes.Structure):
    """Mirror of ``rollio_types::messages::Pose7`` (xyz + quat in wxyz-last)."""

    _fields_ = [
        ("timestamp_us", ctypes.c_uint64),
        ("values", ctypes.c_double * 7),
    ]

    @staticmethod
    def type_name() -> str:
        return "Pose7"


class ParallelVector2(ctypes.Structure):
    """Mirror of ``rollio_types::messages::ParallelVector2``."""

    _fields_ = [
        ("timestamp_us", ctypes.c_uint64),
        ("len", ctypes.c_uint32),
        ("values", ctypes.c_double * MAX_PARALLEL),
    ]

    @staticmethod
    def type_name() -> str:
        return "ParallelVector2"


class FixedStringState64(ctypes.Structure):
    """Mirror of ``rollio_types::messages::FixedStringState64``."""

    _fields_ = [
        ("timestamp_us", ctypes.c_uint64),
        ("data", ctypes.c_uint8 * 64),
        ("len", ctypes.c_uint32),
    ]

    @staticmethod
    def type_name() -> str:
        return "FixedStringState64"

    def decode(self) -> str:
        n = min(int(self.len), 64)
        return bytes(self.data[:n]).decode("utf-8", errors="replace")


assert ctypes.sizeof(FixedStringState64) == 80


class BitsetState1024(ctypes.Structure):
    """Mirror of ``rollio_types::messages::BitsetState1024``."""

    _fields_ = [
        ("timestamp_us", ctypes.c_uint64),
        ("ok", ctypes.c_bool),
        ("_pad", ctypes.c_uint8 * 1),
        ("start_address", ctypes.c_uint16),
        ("count", ctypes.c_uint16),
        ("_pad2", ctypes.c_uint8 * 2),
        ("bits", ctypes.c_uint8 * BITSET_STATE1024_BYTES),
    ]

    @staticmethod
    def type_name() -> str:
        return "BitsetState1024"

    def bit_get(self, index: int) -> bool:
        if index < 0 or index >= int(self.count):
            return False
        return bool((self.bits[index >> 3] >> (index & 7)) & 1)

    def decode_bits(self) -> list[bool]:
        return [self.bit_get(i) for i in range(min(int(self.count), BITSET_STATE1024_BITS))]


assert ctypes.sizeof(BitsetState1024) == 144


# rollio_types::messages::EncodedPacketKind discriminant
ENCODED_PACKET_KIND_PACKET = 1
ENCODED_PACKET_KIND_END_OF_STREAM = 2

ENCODED_PACKET_FLAG_KEYFRAME = 1 << 0


class EncodedPacketHeader(ctypes.Structure):
    """Mirror of ``rollio_types::messages::EncodedPacketHeader``.

    Used as the iceoryx2 user header on the ``recording-packets`` topic.
    """

    _fields_ = [
        ("kind", ctypes.c_uint32),  # EncodedPacketKind: 1 = Packet, 2 = EndOfStream
        ("codec", ctypes.c_uint32),  # EncodedCodecId
        ("flags", ctypes.c_uint32),
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("pixel_format", ctypes.c_uint32),  # PixelFormat discriminant
        ("_reserved0", ctypes.c_uint32),
        ("time_base_num", ctypes.c_uint32),
        ("time_base_den", ctypes.c_uint32),
        # 4-byte pad inserted by ctypes here to 8-align the next i64 field.
        ("pts_us", ctypes.c_int64),
        ("dts_us", ctypes.c_int64),
        ("duration_us", ctypes.c_int64),
        ("sequence_number", ctypes.c_uint64),
        ("source_timestamp_us", ctypes.c_uint64),
        ("source_frame_index", ctypes.c_uint64),
        ("episode_index", ctypes.c_uint32),
        ("payload_len", ctypes.c_uint32),
    ]

    @staticmethod
    def type_name() -> str:
        return "EncodedPacketHeader"

    def is_keyframe(self) -> bool:
        return bool(self.flags & ENCODED_PACKET_FLAG_KEYFRAME)


class SensorFrameHeader(ctypes.Structure):
    """Mirror of the dynamic sensor sample's iceoryx2 user header."""

    _fields_ = [
        ("timestamp_us", ctypes.c_uint64),
        ("sample_index", ctypes.c_uint64),
        ("sensor_kind", ctypes.c_uint32),
        ("dtype", ctypes.c_uint32),
        ("ndim", ctypes.c_uint8),
        ("_pad", ctypes.c_uint8 * 2),
        # ctypes inserts one byte before the u32-aligned shape array.
        ("shape", ctypes.c_uint32 * SENSOR_FRAME_MAX_DIMS),
    ]

    @staticmethod
    def type_name() -> str:
        return "SensorFrameHeader"


assert ctypes.sizeof(SensorFrameHeader) == 56


def payload_type_for_state_kind(state_kind: str):
    """Map a manifest state_kind string to its ctypes payload class."""
    if state_kind in ("joint_position", "joint_velocity", "joint_effort"):
        return JointVector15
    if state_kind in (
        "end_effector_pose",
        "end_effector_twist",
        "end_effector_wrench",
    ):
        # Twist/Wrench currently also ride on the Pose7 buffer in rollio-types.
        return Pose7
    if state_kind in ("parallel_position", "parallel_velocity", "parallel_effort"):
        return ParallelVector2
    raise ValueError(f"unknown state_kind: {state_kind!r}")


def payload_type_for_typed_state(payload_type: str):
    """Map a generic typed-state payload name to its ctypes payload class."""
    if payload_type in ("scalar", "vector", "array", "joint_vector15"):
        return JointVector15
    if payload_type in ("parallel_vector", "parallel_vector2"):
        return ParallelVector2
    if payload_type in ("pose", "pose7"):
        return Pose7
    if payload_type in ("fixed_string64", "string", "text"):
        return FixedStringState64
    if payload_type in ("bitset1024", "bitset"):
        return BitsetState1024
    raise ValueError(f"unknown typed_state payload_type: {payload_type!r}")


def write_state_payload(payload, values: list[float], timestamp_us: int) -> None:
    """Populate a ctypes payload instance from a Python list of floats."""
    payload.timestamp_us = timestamp_us
    if isinstance(payload, Pose7):
        if len(values) != 7:
            raise ValueError(f"Pose7 requires 7 values, got {len(values)}")
        for i, v in enumerate(values):
            payload.values[i] = v
        return
    # JointVector15 / ParallelVector2: variable len within fixed capacity.
    capacity = len(payload.values)
    n = min(len(values), capacity)
    payload.len = n
    for i in range(n):
        payload.values[i] = values[i]


def read_state_values(payload) -> list[float]:
    """Extract the meaningful float values from a ctypes payload."""
    if isinstance(payload, Pose7):
        return list(payload.values)
    n = int(payload.len)
    return [float(payload.values[i]) for i in range(n)]


def read_typed_state_values(payload, payload_type: str) -> list[float]:
    """Extract generic typed-state values from an existing numeric payload."""
    if isinstance(payload, (FixedStringState64, BitsetState1024)):
        return []
    values = read_state_values(payload)
    if payload_type == "scalar":
        return values[:1]
    return values


def read_typed_state_data(payload, payload_type: str) -> dict | None:
    """Extract payload-specific nonnumeric typed-state data, when present."""
    if isinstance(payload, FixedStringState64) or payload_type in (
        "fixed_string64",
        "string",
        "text",
    ):
        return {"value": payload.decode()}
    if isinstance(payload, BitsetState1024) or payload_type in ("bitset1024", "bitset"):
        return {
            "ok": bool(payload.ok),
            "start_address": int(payload.start_address),
            "count": int(payload.count),
            "bits": payload.decode_bits(),
        }
    return None
