from __future__ import annotations

import math
import struct
import threading
import time
from collections.abc import Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from piper_sdk import C_PiperInterface_V3


@dataclass(frozen=True, slots=True)
class PositionFeedback:
    """A copied SDK sample with its original Unix timestamp and SI values."""

    timestamp_s: float
    values: tuple[float, ...]


def joint_positions_to_sdk(positions_rad: Sequence[float]) -> tuple[int, ...]:
    """六轴 rad → SDK 的 0.001°;先检查整组,再允许发送任何 CAN 帧。"""
    if len(positions_rad) != 6:
        raise ValueError("joint target must contain exactly six angles in radians")
    if any(isinstance(v, bool) or not isinstance(v, int | float) for v in positions_rad):
        raise ValueError("joint angles must be numbers, not booleans")
    if not all(math.isfinite(v) for v in positions_rad):
        raise ValueError("joint angles must be finite")
    scaled = tuple(math.degrees(v) * 1000 for v in positions_rad)
    if not all(math.isfinite(v) for v in scaled):
        raise ValueError("joint angle does not fit the SDK's signed 32-bit field")
    raw = tuple(round(v) for v in scaled)
    if any(not -(2**31) <= v < 2**31 for v in raw):
        raise ValueError("joint angle does not fit the SDK's signed 32-bit field")
    return raw


def write_joint_positions_rad(piper: C_PiperInterface_V3, positions_rad: Sequence[float]) -> None:
    """仅做单位转换与 JointCtrl 调用;范围、反馈和轨迹检查由 motion 模块负责。"""
    piper.JointCtrl(*joint_positions_to_sdk(positions_rad))


def joint_mode_parameters(controller: str, speed_percent: int = 10) -> dict[str, int]:
    """One source of truth for wire parameters and preview/trace metadata."""
    if controller not in ("move_j", "js"):
        raise ValueError(f"unsupported joint position controller: {controller!r}")
    if type(speed_percent) is not int or not 1 <= speed_percent <= 10:
        raise ValueError("this commissioning command requires speed_percent in 1..10")
    return {
        "ctrl_mode": 0x01,
        "move_mode": 0x01,
        "move_spd_rate_ctrl": speed_percent,
        "is_mit_mode": 0x00 if controller == "move_j" else 0xAD,
    }


def select_joint_position_mode(piper: C_PiperInterface_V3, speed_percent: int = 10) -> None:
    """CAN / MOVE J / 普通位置速度模式。百分比不等价于 rad/s。"""
    piper.MotionCtrl_2(**joint_mode_parameters("move_j", speed_percent))


def select_joint_follow_mode(piper: C_PiperInterface_V3) -> None:
    """JS: MOVE J plus MIT-pass-through flag; targets remain JointCtrl frames.

    This is NOT the per-joint JointMitCtrl API. Host trajectory constraints
    remain necessary; the percentage field is not a verified JS speed limit.
    """
    piper.MotionCtrl_2(**joint_mode_parameters("js"))


@dataclass(frozen=True, slots=True)
class MotionFeedback:
    positions: tuple[float, ...]
    enabled: tuple[bool, ...]
    can_joint_mode: bool
    at_rest: bool = True
    standby: bool = False
    ctrl_mode: int | None = None
    mode_feed: int | None = None
    motion_status: int | None = None
    status_frame_sequence: int | None = None


class FrameWatchdog:
    """逐帧检查;SDK 的合并时间戳会被任意一对关节更新,不能单独用于运动。"""

    REQUIRED_IDS = (0x2A1, 0x2A5, 0x2A6, 0x2A7, *range(0x261, 0x267))

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.RLock()
        self.received = {}
        self.status_frame_sequence = 0

    def record(self, frame):
        if (
            frame is not None
            and frame.arbitration_id in self.REQUIRED_IDS
            and len(frame.data) == 8
            and not (frame.is_error_frame or frame.is_remote_frame or frame.is_extended_id)
        ):
            # Kernel timestamps catch queued old frames, not just a stalled reader.
            if not _fresh(float(frame.timestamp), 0.2):
                self.received.pop(frame.arbitration_id, None)
                return
            if frame.arbitration_id in (0x2A5, 0x2A6, 0x2A7) and any(
                abs(value) > 3_000_000 for value in struct.unpack(">ii", frame.data)
            ):
                self.received.pop(frame.arbitration_id, None)
                return
            self.received[frame.arbitration_id] = self.clock()
            if frame.arbitration_id == 0x2A1:
                self.status_frame_sequence += 1

    def check(self, max_age_s=0.2):
        now = self.clock()
        missing = [
            can_id
            for can_id in self.REQUIRED_IDS
            if not 0 <= now - self.received.get(can_id, -math.inf) <= max_age_s
        ]
        if missing:
            raise RuntimeError(
                "missing/stale feedback frames: " + ", ".join(f"0x{i:03X}" for i in missing)
            )


class _CheckedSdkTransport:
    """Raise SDK send-status failures that high-level methods otherwise log.

    SDK transport success only means a local send succeeded, never a firmware
    acknowledgement. Other SDK transport operations delegate unchanged.
    """

    def __init__(self, transport):
        self._transport = transport

    def __getattr__(self, name):
        return getattr(self._transport, name)

    def SendCanMessage(self, can_id, data):  # noqa: N802 - SDK transport API
        result = self._transport.SendCanMessage(can_id, data)
        if result is not self._transport.CAN_STATUS.SEND_MESSAGE_SUCCESS:
            raise RuntimeError(f"CAN send failed for 0x{can_id:03X}: {result}")
        return result


class JointMotionBackend:
    """关节运动与显式启用的 IPC 运行时共用的 SDK 适配器。"""

    def __init__(self, piper, watchdog):
        self.piper = piper
        self.watchdog = watchdog
        transport = getattr(piper, "_arm_can", None)
        if transport is not None and not isinstance(transport, _CheckedSdkTransport):
            piper._arm_can = _CheckedSdkTransport(transport)

    @classmethod
    def connect(cls, interface: str):
        from piper_sdk import C_PiperInterface_V3

        watchdog = FrameWatchdog()

        # SDK 0.7.0a1 在构造时把此方法绑定为 CAN 接收回调。
        class WatchedPiper(C_PiperInterface_V3):
            def ParseCANFrame(self, frame):  # noqa: N802 - SDK override
                with watchdog.lock:
                    super().ParseCANFrame(frame)
                    watchdog.record(frame)

        piper = WatchedPiper(interface)
        try:
            piper.ConnectPort(piper_init=False)
        except BaseException:
            piper.DisconnectPort()
            raise
        return cls(piper, watchdog)

    def read(self) -> MotionFeedback:
        with self.watchdog.lock:
            self.watchdog.check()
            feedback = read_joint_feedback(self.piper, max_age_s=0.2)
            if feedback is None:
                raise RuntimeError("joint position feedback is invalid or stale")
            status = self.piper.GetArmStatus().arm_status
            if status.arm_status != 0 or status.err_code != 0:
                raise RuntimeError(
                    f"arm fault: status={status.arm_status}, err_code={status.err_code}"
                )
            motors = self.piper.GetArmLowSpdInfoMsgs()
            enabled = []
            for i in range(1, 7):
                motor = getattr(motors, f"motor_{i}")
                if motor.can_id != 0x260 + i or motor.foc_status_code & 0xBF:
                    raise RuntimeError(f"joint {i}: missing motor identity or driver fault")
                enabled.append(bool(motor.foc_status.driver_enable_status))
            return MotionFeedback(
                positions=feedback.values,
                enabled=tuple(enabled),
                can_joint_mode=status.ctrl_mode == 1 and status.mode_feed == 1,
                at_rest=status.motion_status == 0,
                standby=status.ctrl_mode == 0,
                ctrl_mode=int(status.ctrl_mode),
                mode_feed=int(status.mode_feed),
                motion_status=int(status.motion_status),
                status_frame_sequence=self.watchdog.status_frame_sequence,
            )

    def send(self, positions):
        write_joint_positions_rad(self.piper, positions)

    def read_joint_state(self, max_age_s=0.2):
        """Publish a coherent joint group from the same guarded CAN connection."""
        with self.watchdog.lock:
            self.watchdog.check()
            return read_joint_feedback(self.piper, min(max_age_s, 0.2))

    def send_gripper_width(self, width_m, effort_nm):
        with self.watchdog.lock:
            sample = self.piper.GetArmGripperMsgs_V3()
            state = sample.gripper_state
            if (
                not _fresh(sample.time_stamp, 0.2)
                or int(state.mode) != 0
                or state.status_code & 0x3F
            ):
                raise RuntimeError("gripper feedback stale, faulted or not in width mode")
        self.piper.GripperCtrl(round(width_m * 1_000_000), round(effort_nm * 1000), 0x01, 0)

    def disable_gripper(self):
        self.piper.GripperCtrl(0, 0, 0x00, 0)

    def select_mode(self, *, speed_percent: int = 10):
        select_joint_position_mode(self.piper, speed_percent)

    def select_js_mode(self):
        select_joint_follow_mode(self.piper)

    def enable(self):
        # 1..6 明确只使能机械臂,不调用含夹爪行为的其他便利接口。
        for joint in range(1, 7):
            self.piper.EnableArm(joint)

    def close(self):
        self.piper.DisconnectPort()

    def request_stop(self):
        """Request stop (0x01), never reset/resume (0x02) or disable motors."""
        self.piper.MotionCtrl_1(emergency_stop=0x01, track_ctrl=0x00, grag_teach_ctrl=0x00)


def _fresh(timestamp: float, max_age_s: float) -> bool:
    return timestamp > 0 and math.isfinite(timestamp) and 0 <= time.time() - timestamp <= max_age_s


def read_joint_positions_rad(
    piper: C_PiperInterface_V3,
    max_age_s: float = 0.5,
) -> list[float] | None:
    """读取六个关节的位置 (rad)。反馈无效或过期时返回 None。"""
    feedback = read_joint_feedback(piper, max_age_s)
    return list(feedback.values) if feedback is not None else None


def read_gripper_position_m(
    piper: C_PiperInterface_V3,
    max_age_s: float = 0.5,
) -> float | None:
    """读取夹爪开度 (m)。无有效反馈时返回 None。"""
    feedback = read_gripper_feedback(piper, max_age_s)
    return feedback.values[0] if feedback is not None else None


def read_joint_feedback(
    piper: C_PiperInterface_V3,
    max_age_s: float = 0.5,
) -> PositionFeedback | None:
    """复制六轴关节角 (rad) 并保留 SDK 接收时间。"""
    feedback = piper.GetArmJointMsgs()
    timestamp = float(feedback.time_stamp)
    if not _fresh(timestamp, max_age_s):
        return None
    state = feedback.joint_state
    values = tuple(math.radians(getattr(state, f"joint_{i}") * 0.001) for i in range(1, 7))
    if not all(math.isfinite(value) for value in values):
        return None
    return PositionFeedback(timestamp, values)


def read_gripper_feedback(
    piper: C_PiperInterface_V3,
    max_age_s: float = 0.5,
) -> PositionFeedback | None:
    """复制夹爪开度 (m)。SDK 行程已由用户实测核对。"""
    feedback = piper.GetArmGripperMsgs()
    timestamp = float(feedback.time_stamp)
    if not _fresh(timestamp, max_age_s):
        return None
    value = float(feedback.gripper_state.grippers_angle) * 1e-6
    if not math.isfinite(value):
        return None
    return PositionFeedback(timestamp, (value,))
