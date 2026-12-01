"""C layouts matching rollio-types/src/messages.rs and Nero's IPC types."""

from __future__ import annotations

import ctypes
import math
from typing import ClassVar


def _fill(msg, timestamp_us: int, values: list[float], capacity: int):
    if not 0 < timestamp_us < 2**64:
        raise ValueError("timestamp_us must be a positive u64")
    if not 1 <= len(values) <= capacity:
        raise ValueError(f"expected between 1 and {capacity} values")
    if not all(math.isfinite(value) for value in values):
        raise ValueError("state values must be finite")
    msg.timestamp_us = timestamp_us
    msg.len = len(values)
    for i, value in enumerate(values):
        msg.values[i] = value
    return msg


class JointVector15(ctypes.Structure):
    _fields_: ClassVar = [
        ("timestamp_us", ctypes.c_uint64),
        ("len", ctypes.c_uint32),
        ("values", ctypes.c_double * 15),
    ]

    @classmethod
    def type_name(cls) -> str:
        return "JointVector15"

    @classmethod
    def from_values(cls, timestamp_us: int, values: list[float]) -> JointVector15:
        return _fill(cls(), timestamp_us, values, 15)


class ParallelVector2(ctypes.Structure):
    _fields_: ClassVar = [
        ("timestamp_us", ctypes.c_uint64),
        ("len", ctypes.c_uint32),
        ("values", ctypes.c_double * 2),
    ]

    @classmethod
    def type_name(cls) -> str:
        return "ParallelVector2"

    @classmethod
    def from_values(cls, timestamp_us: int, values: list[float]) -> ParallelVector2:
        return _fill(cls(), timestamp_us, values, 2)


class Pose7(ctypes.Structure):
    """Rust/Nero Pose7: u64 timestamp + seven f64, xyz(m) + quaternion(xyzw)."""

    _fields_: ClassVar = [
        ("timestamp_us", ctypes.c_uint64),
        ("values", ctypes.c_double * 7),
    ]

    @classmethod
    def type_name(cls) -> str:
        return "Pose7"

    @classmethod
    def from_values(cls, timestamp_us: int, values: list[float]) -> Pose7:
        if not 0 < timestamp_us < 2**64:
            raise ValueError("timestamp_us must be a positive u64")
        if len(values) != 7 or not all(math.isfinite(v) for v in values):
            raise ValueError("Pose7 requires seven finite values")
        if abs(math.hypot(*values[3:]) - 1) > 1e-6:
            raise ValueError("Pose7 requires a unit quaternion in xyzw order")
        msg = cls()
        msg.timestamp_us = timestamp_us
        msg.values[:] = values
        return msg


class DeviceChannelMode(ctypes.Structure):
    _fields_: ClassVar = [("value", ctypes.c_int32)]

    @classmethod
    def type_name(cls) -> str:
        return "DeviceChannelMode"


class ControlEvent(ctypes.Structure):
    # Rust enum: i32 tag, padding to offset 8, 16-byte payload union.
    # Shutdown (tag=4) and FaultShutdown (tag=6); recording payloads are ignored.
    _fields_: ClassVar = [("tag", ctypes.c_int32), ("payload", ctypes.c_uint64 * 2)]

    @classmethod
    def type_name(cls) -> str:
        return "ControlEvent"
