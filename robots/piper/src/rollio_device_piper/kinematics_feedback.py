"""Passive, per-frame observations for FK; never sends a CAN command.

SDK GetArmJointMsgs/GetArmEndPoseMsgs use one timestamp for three CAN frames.
This collector requires every constituent frame to be fresh and close in time.
It decodes the same signed big-endian fields as SDK 0.7.0a1, without depending
on mutable SDK aggregate objects or confusing host SDK FK with firmware pose.
CAN has no common six-frame sample counter: bounded skew is not synchrony.
"""

from __future__ import annotations

import math
import struct
import threading
import time
from dataclasses import dataclass
from functools import lru_cache

from .backend import PositionFeedback
from .kinematics import rpy_pose7

JOINT_IDS = (0x2A5, 0x2A6, 0x2A7)
POSE_IDS = (0x2A2, 0x2A3, 0x2A4)
MAX_AGE_S = 0.2
MAX_SKEW_S = 0.03


@dataclass(frozen=True, slots=True)
class KinematicsSample:
    joints: PositionFeedback
    end_pose: PositionFeedback
    frame_timestamps: tuple[float, ...]


class FeedbackCollector:
    def __init__(self, *, clock=time.monotonic, wall_clock=time.time):
        self.clock = clock
        self.wall_clock = wall_clock
        self.lock = threading.RLock()
        self.frames = {}

    def record(self, frame):
        if frame is None or frame.arbitration_id not in (*JOINT_IDS, *POSE_IDS):
            return
        can_id = frame.arbitration_id
        with self.lock:
            if (
                len(frame.data) != 8
                or frame.is_error_frame
                or frame.is_remote_frame
                or frame.is_extended_id
                or not math.isfinite(frame.timestamp)
                or not 0 <= self.wall_clock() - frame.timestamp <= MAX_AGE_S
            ):
                self.frames.pop(can_id, None)
                return
            raw = struct.unpack(">ii", frame.data)
            bounds = (
                (3_000_000, 3_000_000)
                if can_id in JOINT_IDS
                else {
                    0x2A2: (1_000_000, 1_000_000),
                    0x2A3: (1_000_000, 361_000),
                    0x2A4: (361_000, 361_000),
                }[can_id]
            )
            if any(abs(v) > bound for v, bound in zip(raw, bounds, strict=True)):
                self.frames.pop(can_id, None)
                return
            previous = self.frames.get(can_id)
            if previous is not None and frame.timestamp <= previous[0]:
                return
            self.frames[can_id] = (float(frame.timestamp), self.clock(), raw)

    def _group(self, ids):
        now, wall = self.clock(), self.wall_clock()
        rows = [self.frames.get(can_id) for can_id in ids]
        if any(
            row is None or not 0 <= now - row[1] <= MAX_AGE_S or not 0 <= wall - row[0] <= MAX_AGE_S
            for row in rows
        ):
            return None
        stamps = tuple(row[0] for row in rows)
        if max(stamps) - min(stamps) > MAX_SKEW_S:
            return None
        return stamps, tuple(v for row in rows for v in row[2])

    def read_joints(self) -> PositionFeedback | None:
        with self.lock:
            group = self._group(JOINT_IDS)
            if group is None:
                return None
            stamps, raw = group
            return PositionFeedback(max(stamps), tuple(math.radians(v * 0.001) for v in raw))

    def snapshot(self) -> KinematicsSample | None:
        with self.lock:
            joint, pose = self._group(JOINT_IDS), self._group(POSE_IDS)
            if joint is None or pose is None:
                return None
            stamps = (*joint[0], *pose[0])
            if max(stamps) - min(stamps) > MAX_SKEW_S:
                return None
            xyz_rpy = [v * 1e-6 for v in pose[1][:3]] + [
                math.radians(v * 0.001) for v in pose[1][3:]
            ]
            return KinematicsSample(
                PositionFeedback(max(joint[0]), tuple(math.radians(v * 0.001) for v in joint[1])),
                PositionFeedback(max(pose[0]), tuple(rpy_pose7(xyz_rpy))),
                stamps,
            )


@lru_cache(maxsize=4)
def _observed_sdk_type(sdk_type):
    # SDK instances are singletons by interface. A stable subclass and an
    # instance-owned collector let a later connection use a new observation set.
    class ObservedPiper(sdk_type):
        def ParseCANFrame(self, frame):  # noqa: N802 - SDK callback
            super().ParseCANFrame(frame)
            collector = getattr(self, "_rollio_fk_collector", None)
            if collector is not None:
                collector.record(frame)

    return ObservedPiper


class KinematicsBackend:
    """Receive-only SDK connection: API exposes observations and close only."""

    def __init__(self, piper, collector):
        self.piper = piper
        self.collector = collector

    @classmethod
    def connect(cls, interface):
        from piper_sdk import C_PiperInterface_V3

        collector = FeedbackCollector()

        sdk_type = _observed_sdk_type(C_PiperInterface_V3)
        piper = sdk_type(interface)
        if (
            not isinstance(piper, sdk_type)
            or getattr(piper, "_rollio_fk_collector", None) is not None
        ):
            raise RuntimeError("CAN interface already owned by another SDK backend in this process")
        piper._rollio_fk_collector = collector
        try:
            piper.ConnectPort(piper_init=False)
        except BaseException:
            try:
                piper.DisconnectPort()
            finally:
                piper._rollio_fk_collector = None
            raise
        return cls(piper, collector)

    def read_joints(self):
        return self.collector.read_joints()

    def snapshot(self):
        return self.collector.snapshot()

    def close(self):
        try:
            self.piper.DisconnectPort()
        finally:
            self.piper._rollio_fk_collector = None
