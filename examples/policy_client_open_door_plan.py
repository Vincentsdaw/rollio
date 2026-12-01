#!/usr/bin/env python3
"""Rollio policy client: deterministic open-door action planner.

This script does not rely on model inference. It streams staged actions
(return to initial pose -> pre-grasp -> grasp -> close gripper ->
rotate door handle -> play open-door trajectory -> return to handle -> retract)
to ``rollio-device-cmd`` at a fixed rate via ``Client.publish_action(...)``.

Typical usage:

  # Connect WebSocket policy cmd; test the full flow with a fixed handle pose
  python3 test_arm/iox2-opendoor/scripts/policy_client_open_door_plan.py \\
    --transport websocket --url ws://localhost:9100 \\
    --handle-pos 0.42 -0.10 0.32 \\
    --open-trajectory /path/to/open_traj.json \\
    --return-trajectory /path/to/return_traj.json

  # Run only through pre-grasp to verify poses are safe
  python3 test_arm/iox2-opendoor/scripts/policy_client_open_door_plan.py \
    --transport websocket --url ws://192.168.31.71:9100 \
    --handle-pos 0.3 0.0 0.45 --stop-after pre_grasp

  # Wait for manual confirmation before each stage
  python3 test_arm/iox2-opendoor/scripts/policy_client_open_door_plan.py \\
    --transport websocket --url ws://localhost:9100 \\
    --handle-pos 0.3 -0.10 0.32 --prompt-between-stages

  # Safer pose debugging: use observed end-effector pose as home; skip 90 deg grasp rotation
  python3 scripts/policy_client_open_door_plan.py \
    --transport websocket --url ws://192.168.31.143:9100 \
    --handle-pos 0.36 0.17 0.27 --stop-after pre_grasp \
    --use-observed-initial --use-current-as-home --gripper-align-deg 0 --hold-final-s 30
  # To retract automatically after holding, add: --return-home-on-exit

Note: the script waits for at least one observation frame before sending actions.
If the cmd config has no ``[[devices.observations]]``, or the observed device is not
publishing, the script errors after ``--stage-timeout-margin`` instead of hanging.
Observations are not prefetched by default; add ``--use-observed-initial`` if you need
the current observed pose as the first segment start.

Required topic setup:

  * Arm Cartesian action target:
    ``policy_cmd/endpose/states/end_effector_pose`` with message value
    ``[x, y, z, qx, qy, qz, qw]``.
  * Gripper action target:
    ``*/parallel_position``; auto-matched by default; usually only ``values[0]`` is used.

FSM only, six-DOF assist disabled:

  python3 scripts/policy_client_open_door_plan.py \
    --transport websocket --url ws://192.168.31.143:9100 \
    --task-config configs/task.yaml \
    --handle-pos 0.36 0.17 0.27 \
    --use-station-fsm

FSM + six-DOF assist enabled:

  python3 scripts/policy_client_open_door_plan.py \
    --transport websocket --url ws://192.168.31.143:9100 \
    --task-config configs/task.yaml \
    --handle-pos 0.30 0.00 0.25 \
    --enable-sixdof-assist \
    --door-target-angle-deg 40 \
    --sixdof-step-mm 20 \
    --sixdof-step-ms 100 \
    --sixdof-max-forward-mm 200 \
    --sixdof-max-yaw-deg -6 \
    --sixdof-assist-timeout-s 3

  ``--enable-sixdof-assist`` automatically enables the station FSM lifecycle; no need
  to add ``--use-station-fsm`` separately.

TODO:

  * Compute door-handle GT pose from fixed door-frame calibration, door state, and
    six-DOF platform state, replacing the fixed ``--handle-pos`` point.
  * Feed back door angle and lock state; after ``open_trajectory``, decide whether
    six-DOF platform assist is needed.
  * Integrate six-DOF platform control to supplement motion when the door does not open
    enough, and sync platform return-to-zero during retract.
  * Wire real-device safety limits, collision checks, and velocity limits into
    pre-stage validation.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import time
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any

from open_door_task_config import add_task_config_arguments, apply_task_config_defaults

if TYPE_CHECKING:
    from rollio_policy_client import Client, ManifestActionTarget, ObservationSnapshot

POSE_STATE_KIND = "end_effector_pose"
JOINT_STATE_KIND = "joint_position"
GRIPPER_STATE_KIND = "parallel_position"

STAGE_ORDER = (
    "open_gripper",
    "home",
    "pre_grasp",
    "grasp",
    "close_gripper",
    "rotate_handle",
    "open_trajectory",
    "sixdof_assist_placeholder",
    "return_trajectory",
    "release_gripper",
    "retreat_home",
)

DEFAULT_HOME_JOINTS = [0.0, 0.0, 0.0, math.pi / 2.0, 0.0, -math.pi / 2.0]
# DEFAULT_HOME_EE_POSE = [0.29, 0.0, 0.29, 0.0, 0.0, 0.0, 1.0]
DEFAULT_HOME_EE_POSE = [0.28, 0, 0.22, 0.0, 0.0, 0.0, 1.0]

STATION_DOOR_CMD = "station/devices/door/command"
STATION_DOOR_ACK = "station/devices/door/ack"
STATION_SIXDOF_CMD = "station/devices/sixdof/command"
STATION_SIXDOF_ACK = "station/devices/sixdof/ack"
STATION_FSM_CMD = "station/device_fsm/cmd"
STATION_FSM_STATE = "station/device_fsm/state"
STATION_FSM_BOARD = "station/device_fsm/blackboard"

STATION_MAX_PUB = 4
STATION_MAX_SUB = 8
STATION_MAX_NODES = 8
STATION_POLL_S = 0.005


def clamp01(value: float) -> float:
    return min(1.0, max(0.0, value))


def lerp(a: float, b: float, u: float) -> float:
    return a + (b - a) * u


def lerp_list(a: Sequence[float], b: Sequence[float], u: float) -> list[float]:
    n = min(len(a), len(b))
    return [lerp(float(a[i]), float(b[i]), u) for i in range(n)]


def norm(values: Iterable[float]) -> float:
    return math.sqrt(sum(float(v) * float(v) for v in values))


def normalize_vector(values: Sequence[float]) -> list[float]:
    length = norm(values)
    if length <= 1e-12:
        raise ValueError(f"cannot normalize near-zero vector: {values}")
    return [float(v) / length for v in values]


def normalize_quat(q: Sequence[float]) -> list[float]:
    out = normalize_vector(q)
    if out[3] < 0.0:
        out = [-v for v in out]
    return out


def quat_conjugate(q: Sequence[float]) -> list[float]:
    return [-float(q[0]), -float(q[1]), -float(q[2]), float(q[3])]


def quat_multiply(a: Sequence[float], b: Sequence[float]) -> list[float]:
    """Hamilton product for w-last quaternions: [qx, qy, qz, qw]."""

    ax, ay, az, aw = [float(v) for v in a]
    bx, by, bz, bw = [float(v) for v in b]
    return normalize_quat(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]
    )


def quat_from_axis_angle(axis: Sequence[float], angle_rad: float) -> list[float]:
    axis = normalize_vector(axis)
    half = angle_rad / 2.0
    s = math.sin(half)
    return normalize_quat([axis[0] * s, axis[1] * s, axis[2] * s, math.cos(half)])


def axis_name_to_vector(axis: str) -> list[float]:
    if axis == "x":
        return [1.0, 0.0, 0.0]
    if axis == "y":
        return [0.0, 1.0, 0.0]
    if axis == "z":
        return [0.0, 0.0, 1.0]
    raise ValueError(f"unknown axis: {axis!r}")


def apply_quat_delta(
    q: Sequence[float],
    *,
    axis: str,
    angle_deg: float,
    frame: str,
) -> list[float]:
    delta = quat_from_axis_angle(axis_name_to_vector(axis), math.radians(angle_deg))
    if frame == "local":
        return quat_multiply(q, delta)
    if frame == "world":
        return quat_multiply(delta, q)
    raise ValueError(f"frame must be local or world, got {frame!r}")


def quat_rotate_vector(q: Sequence[float], v: Sequence[float]) -> list[float]:
    q = normalize_quat(q)
    qv = [q[0], q[1], q[2]]
    vec = [float(v[0]), float(v[1]), float(v[2])]

    def cross(a: Sequence[float], b: Sequence[float]) -> list[float]:
        return [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]

    uv = cross(qv, vec)
    uuv = cross(qv, uv)
    return [vec[i] + 2.0 * (q[3] * uv[i] + uuv[i]) for i in range(3)]


def quat_slerp(a: Sequence[float], b: Sequence[float], u: float) -> list[float]:
    a = normalize_quat(a)
    b = normalize_quat(b)
    dot = sum(a[i] * b[i] for i in range(4))
    if dot < 0.0:
        b = [-v for v in b]
        dot = -dot
    if dot > 0.9995:
        return normalize_quat(lerp_list(a, b, u))
    theta_0 = math.acos(max(-1.0, min(1.0, dot)))
    theta = theta_0 * u
    sin_theta = math.sin(theta)
    sin_theta_0 = math.sin(theta_0)
    s0 = math.cos(theta) - dot * sin_theta / sin_theta_0
    s1 = sin_theta / sin_theta_0
    return normalize_quat([s0 * a[i] + s1 * b[i] for i in range(4)])


def max_abs_delta(a: Sequence[float], b: Sequence[float]) -> float:
    n = min(len(a), len(b))
    if n == 0:
        return math.inf
    return max(abs(float(a[idx]) - float(b[idx])) for idx in range(n))


def quat_angle_deg(a: Sequence[float], b: Sequence[float]) -> float:
    qa = normalize_quat(a[:4])
    qb = normalize_quat(b[:4])
    dot = abs(sum(qa[idx] * qb[idx] for idx in range(4)))
    dot = max(-1.0, min(1.0, dot))
    return math.degrees(2.0 * math.acos(dot))


def pose_error(actual: Sequence[float], target: Sequence[float]) -> tuple[float, float]:
    pos = norm(float(actual[idx]) - float(target[idx]) for idx in range(3))
    rot = quat_angle_deg(actual[3:7], target[3:7])
    return pos, rot


def pose_lerp(a: Sequence[float], b: Sequence[float], u: float) -> list[float]:
    return lerp_list(a[:3], b[:3], u) + quat_slerp(a[3:7], b[3:7], u)


@dataclass(frozen=True)
class TimedPose:
    t: float
    pose: list[float]


@dataclass
class PosePath:
    waypoints: list[TimedPose]

    @property
    def duration_s(self) -> float:
        return max(0.0, self.waypoints[-1].t) if self.waypoints else 0.0

    @property
    def start(self) -> list[float]:
        return list(self.waypoints[0].pose)

    @property
    def end(self) -> list[float]:
        return list(self.waypoints[-1].pose)

    def at(self, elapsed_s: float) -> list[float]:
        if not self.waypoints:
            raise ValueError("empty pose path")
        if elapsed_s <= self.waypoints[0].t:
            return list(self.waypoints[0].pose)
        for idx in range(1, len(self.waypoints)):
            prev = self.waypoints[idx - 1]
            curr = self.waypoints[idx]
            if elapsed_s <= curr.t:
                span = max(1e-9, curr.t - prev.t)
                return pose_lerp(prev.pose, curr.pose, clamp01((elapsed_s - prev.t) / span))
        return list(self.waypoints[-1].pose)


@dataclass
class JointPath:
    start: list[float]
    end: list[float]
    duration_s: float

    def at(self, elapsed_s: float) -> list[float]:
        return lerp_list(self.start, self.end, clamp01(elapsed_s / max(1e-9, self.duration_s)))


@dataclass
class StagePlan:
    name: str  # stage name
    description: str  # action description
    duration_s: float  # stage duration in seconds
    pose_path: PosePath | None  # end-effector pose path trajectory
    joint_path: JointPath | None  # joint position path trajectory
    gripper_start_m: float  # parallel gripper start position
    gripper_end_m: float  # parallel gripper end position

    def pose_at(self, elapsed_s: float, fallback: Sequence[float]) -> list[float]:
        if self.pose_path is None:
            return list(fallback[:7])
        return self.pose_path.at(elapsed_s)

    def joints_at(self, elapsed_s: float, fallback: Sequence[float]) -> list[float]:
        if self.joint_path is None:
            return list(fallback)
        return self.joint_path.at(elapsed_s)

    def gripper_at(self, elapsed_s: float) -> float:
        u = clamp01(elapsed_s / max(1e-9, self.duration_s))
        return lerp(self.gripper_start_m, self.gripper_end_m, u)


@dataclass
class SixdofAssistState:
    traveled_mm: float = 0.0
    traveled_yaw_deg: float = 0.0

    def has_motion(self) -> bool:
        return abs(self.traveled_mm) > 1e-6 or abs(self.traveled_yaw_deg) > 1e-6

    def clear(self) -> None:
        self.traveled_mm = 0.0
        self.traveled_yaw_deg = 0.0


class TrajectoryRecorder:
    def __init__(self, path: Path | None) -> None:
        self.path = path
        self.started = time.monotonic()
        self._file = None
        if path is not None:
            path.parent.mkdir(parents=True, exist_ok=True)
            self._file = path.open("w", encoding="utf-8")

    @property
    def enabled(self) -> bool:
        return self._file is not None

    def write(self, record: dict[str, Any]) -> None:
        if self._file is None:
            return
        record.setdefault("monotonic_s", time.monotonic() - self.started)
        self._file.write(json.dumps(record, ensure_ascii=False, separators=(",", ":")) + "\n")
        self._file.flush()

    def close(self) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None


class StationIpc:
    def __init__(self, args: argparse.Namespace) -> None:
        import iceoryx2
        import iceoryx2.blackboard_extensions
        from station.device_fsm import DeviceFSMState
        from station.ipc.types import (
            DeviceFSMCommandMsg,
            DeviceFSMStateMsg,
            DoorAck,
            DoorAction,
            DoorCommand,
            FsmBoardKey,
            SixdofAck,
            SixdofAction,
            SixdofCommand,
        )

        self.args = args
        self.iceoryx2 = iceoryx2
        self.DeviceFSMCommandMsg = DeviceFSMCommandMsg
        self.DeviceFSMState = DeviceFSMState
        self.DeviceFSMStateMsg = DeviceFSMStateMsg
        self.DoorAck = DoorAck
        self.DoorAction = DoorAction
        self.DoorCommand = DoorCommand
        self.FsmBoardKey = FsmBoardKey
        self.SixdofAck = SixdofAck
        self.SixdofAction = SixdofAction
        self.SixdofCommand = SixdofCommand
        self.node = iceoryx2.NodeBuilder.new().create(iceoryx2.ServiceType.Ipc)
        self._pubs: dict[tuple[str, type], Any] = {}
        self._subs: dict[tuple[str, type], Any] = {}
        self._request_id = int(time.time() * 1000) % 1_000_000_000

    def _next_request_id(self) -> int:
        self._request_id += 1
        return self._request_id

    def _open_pub(self, service_name: str, payload_type: type) -> Any:
        key = (service_name, payload_type)
        if key not in self._pubs:
            self._pubs[key] = (
                self.node.service_builder(self.iceoryx2.ServiceName.new(service_name))
                .publish_subscribe(payload_type)
                .max_publishers(STATION_MAX_PUB)
                .max_subscribers(STATION_MAX_SUB)
                .max_nodes(STATION_MAX_NODES)
                .open_or_create()
                .publisher_builder()
                .create()
            )
        return self._pubs[key]

    def _open_sub(self, service_name: str, payload_type: type) -> Any:
        key = (service_name, payload_type)
        if key not in self._subs:
            self._subs[key] = (
                self.node.service_builder(self.iceoryx2.ServiceName.new(service_name))
                .publish_subscribe(payload_type)
                .max_publishers(STATION_MAX_PUB)
                .max_subscribers(STATION_MAX_SUB)
                .max_nodes(STATION_MAX_NODES)
                .open_or_create()
                .subscriber_builder()
                .create()
            )
        return self._subs[key]

    def _recv_match(self, sub: Any, predicate: Any, timeout_s: float | None = None) -> Any | None:
        deadline = time.monotonic() + float(timeout_s or self.args.station_ack_timeout_s)
        while time.monotonic() < deadline:
            sample = sub.receive()
            if sample is not None:
                payload = sample.payload()[0]
                if predicate(payload):
                    return payload
                continue
            time.sleep(STATION_POLL_S)
        return None

    def _send_command(
        self,
        *,
        cmd_service: str,
        ack_service: str,
        cmd_type: type,
        ack_type: type,
        cmd: Any,
        label: str,
    ) -> Any:
        request_id = self._next_request_id()
        cmd.request_id = request_id
        pub = self._open_pub(cmd_service, cmd_type)
        sub = self._open_sub(ack_service, ack_type)
        time.sleep(0.02)
        pub.send_copy(cmd)
        ack = self._recv_match(sub, lambda item, rid=request_id: item.request_id == rid)
        if ack is None:
            raise RuntimeError(f"{label}: no ack within {self.args.station_ack_timeout_s:.3f}s")
        if int(ack.status) != 0:
            message = self._decode_error(ack)
            raise RuntimeError(f"{label}: ack status={ack.status} msg={message!r}")
        return ack

    def _decode_error(self, ack: Any) -> str:
        try:
            from station.ipc.types import decode_field

            return str(decode_field(ack.error_msg))
        except Exception:
            return ""

    def door_angle_deg(self) -> float | None:
        cmd = self.DoorCommand()
        cmd.action.tag = self.DoorAction.GET_DOOR_ANGLE
        ack = self._send_command(
            cmd_service=STATION_DOOR_CMD,
            ack_service=STATION_DOOR_ACK,
            cmd_type=self.DoorCommand,
            ack_type=self.DoorAck,
            cmd=cmd,
            label="GET_DOOR_ANGLE",
        )
        try:
            return float(ack.result._data.f64_val)
        except Exception:
            return None

    def set_sixdof_offset(self, *, forward_mm: float, yaw_deg: float, time_ms: int) -> None:
        cmd = self.SixdofCommand()
        cmd.action.tag = self.SixdofAction.SET_OFFSET
        values = cmd.action._data.pose.values
        for idx in range(len(values)):
            values[idx] = 0.0
        values[2] = float(yaw_deg)
        values[4] = -float(forward_mm)
        cmd.action._data.pose.time_ms = int(time_ms)
        self._send_command(
            cmd_service=STATION_SIXDOF_CMD,
            ack_service=STATION_SIXDOF_ACK,
            cmd_type=self.SixdofCommand,
            ack_type=self.SixdofAck,
            cmd=cmd,
            label=f"SIXDOF_SET_OFFSET forward={forward_mm:.1f}mm yaw={yaw_deg:.2f}deg",
        )

    def _state_value(self, name: str) -> str:
        return str(getattr(self.DeviceFSMState, name).value)

    def _state_matches(self, actual: str | None, expected: str) -> bool:
        return actual is not None and actual.lower() == expected.lower()

    def read_fsm_state(self) -> str | None:
        try:
            service = (
                self.node.service_builder(self.iceoryx2.ServiceName.new(STATION_FSM_BOARD))
                .blackboard_opener(self.FsmBoardKey)
                .open()
            )
            reader = service.reader_builder().create()
            entry = reader.entry(self.FsmBoardKey(id=0), self.DeviceFSMStateMsg)
            return str(entry.get().decode_as(self.DeviceFSMStateMsg).to_str())
        except Exception:
            return None

    def _send_fsm(self, tag: int) -> None:
        msg = self.DeviceFSMCommandMsg()
        msg.tag = int(tag)
        self._open_pub(STATION_FSM_CMD, self.DeviceFSMCommandMsg).send_copy(msg)

    def _wait_fsm_state(self, sub: Any, target_value: str, timeout_s: float) -> str | None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            sample = sub.receive()
            if sample is not None:
                state = str(sample.payload()[0].to_str())
                if self._state_matches(state, target_value):
                    return state
                continue
            state = self.read_fsm_state()
            if self._state_matches(state, target_value):
                return state
            time.sleep(STATION_POLL_S)
        return None

    def _drive_fsm(self, transitions: Sequence[tuple[int | None, Any]], label: str) -> None:
        sub = self._open_sub(STATION_FSM_STATE, self.DeviceFSMStateMsg)
        time.sleep(0.05)
        while sub.receive() is not None:
            pass
        seen: list[str] = []
        for tag, target in transitions:
            if tag is not None:
                self._send_fsm(tag)
            target_value = str(target.value)
            state = self._wait_fsm_state(sub, target_value, timeout_s=10.0)
            if state is None:
                raise RuntimeError(f"{label}: timeout waiting for FSM state={target_value}")
            seen.append(state)
        print(f"station fsm {label}: {' -> '.join(seen)}")

    def ensure_executing(self, *, force_abort: bool) -> None:
        state = self.read_fsm_state()
        idle = self._state_value("IDLE")
        ready = self._state_value("READY")
        executing = self._state_value("EXECUTING")
        if self._state_matches(state, executing):
            print("station fsm: already EXECUTING")
            return
        if (
            state is not None
            and not self._state_matches(state, idle)
            and not self._state_matches(state, ready)
        ):
            if not force_abort:
                raise RuntimeError(
                    f"station fsm is {state!r}; use --station-fsm-force-abort to recover before starting"
                )
            self.abort_to_idle()
            state = idle
        if self._state_matches(state, ready):
            self._drive_fsm(
                [(self.DeviceFSMCommandMsg.START, self.DeviceFSMState.EXECUTING)],
                "READY -> EXECUTING",
            )
            return
        self._drive_fsm(
            [
                (self.DeviceFSMCommandMsg.INIT, self.DeviceFSMState.INITIALIZING),
                (None, self.DeviceFSMState.READY),
                (self.DeviceFSMCommandMsg.START, self.DeviceFSMState.EXECUTING),
            ],
            "IDLE -> EXECUTING",
        )

    def finish_to_idle(self) -> None:
        if self._state_matches(self.read_fsm_state(), self._state_value("IDLE")):
            print("station fsm: already IDLE")
            return
        self._drive_fsm(
            [
                (self.DeviceFSMCommandMsg.VALIDATE, self.DeviceFSMState.VALIDATING),
                (self.DeviceFSMCommandMsg.RESET, self.DeviceFSMState.POST_PROCESSING),
                (None, self.DeviceFSMState.IDLE),
            ],
            "EXECUTING -> IDLE",
        )

    def abort_to_idle(self) -> None:
        sub = self._open_sub(STATION_FSM_STATE, self.DeviceFSMStateMsg)
        time.sleep(0.05)
        while sub.receive() is not None:
            pass
        self._send_fsm(self.DeviceFSMCommandMsg.ABORT)
        idle = self._state_value("IDLE")
        state = self._wait_fsm_state(sub, idle, timeout_s=10.0)
        if state is None:
            raise RuntimeError("station fsm abort: timeout waiting for IDLE")
        print(f"station fsm abort: {state}")

    def assist_sequential(self, args: argparse.Namespace, state: SixdofAssistState) -> bool:
        print(
            "sixdof assist: start "
            f"target={args.door_target_angle_deg:.1f}deg "
            f"step={args.sixdof_step_mm:.1f}mm max={args.sixdof_max_forward_mm:.1f}mm "
            f"max_yaw={args.sixdof_max_yaw_deg:.2f}deg"
        )
        traveled_mm = 0.0
        total_yaw_deg = 0.0
        started = time.monotonic()
        while True:
            if time.monotonic() - started > args.sixdof_assist_timeout_s:
                print(f"sixdof assist: timeout {args.sixdof_assist_timeout_s:.3f}s")
                break
            angle = self.door_angle_deg()
            if angle is not None:
                print(f"sixdof assist: door_angle={angle:.2f}deg")
            if angle is not None and angle >= args.door_target_angle_deg:
                state.traveled_mm = traveled_mm
                state.traveled_yaw_deg = total_yaw_deg
                print(f"sixdof assist: reached angle={angle:.2f}deg")
                return True
            if traveled_mm >= args.sixdof_max_forward_mm:
                print(f"sixdof assist: max travel reached {args.sixdof_max_forward_mm:.1f}mm")
                break
            actual_step = min(args.sixdof_step_mm, args.sixdof_max_forward_mm - traveled_mm)
            delta_yaw = (
                (actual_step / args.sixdof_max_forward_mm) * args.sixdof_max_yaw_deg
                if args.sixdof_max_forward_mm > 0.0
                else 0.0
            )
            self.set_sixdof_offset(
                forward_mm=actual_step,
                yaw_deg=delta_yaw,
                time_ms=args.sixdof_step_ms,
            )
            traveled_mm += actual_step
            total_yaw_deg += delta_yaw
            state.traveled_mm = traveled_mm
            state.traveled_yaw_deg = total_yaw_deg
            time.sleep(max(0.0, args.sixdof_step_ms / 1000.0))
        state.traveled_mm = traveled_mm
        state.traveled_yaw_deg = total_yaw_deg
        print(
            "sixdof assist: not reached, "
            f"traveled={state.traveled_mm:.1f}mm yaw={state.traveled_yaw_deg:.2f}deg"
        )
        return False

    def return_sixdof(self, args: argparse.Namespace, state: SixdofAssistState) -> bool:
        if not state.has_motion():
            return True
        time_ms = args.sixdof_return_time_ms
        if time_ms <= 0:
            steps = max(1.0, abs(state.traveled_mm) / max(1e-6, args.sixdof_step_mm))
            time_ms = max(args.sixdof_step_ms, int(steps * args.sixdof_step_ms))
        print(
            "sixdof return: "
            f"forward={-state.traveled_mm:.1f}mm yaw={-state.traveled_yaw_deg:.2f}deg "
            f"time_ms={time_ms}"
        )
        self.set_sixdof_offset(
            forward_mm=-state.traveled_mm,
            yaw_deg=-state.traveled_yaw_deg,
            time_ms=time_ms,
        )
        time.sleep(max(0.0, time_ms / 1000.0))
        state.clear()
        print("sixdof return: done")
        return True


def linear_pose_path(start: Sequence[float], end: Sequence[float], duration_s: float) -> PosePath:
    duration_s = max(1e-3, float(duration_s))
    return PosePath([TimedPose(0.0, list(start[:7])), TimedPose(duration_s, list(end[:7]))])


def hold_pose_path(pose: Sequence[float], duration_s: float) -> PosePath:
    duration_s = max(1e-3, float(duration_s))
    pose = list(pose[:7])
    return PosePath([TimedPose(0.0, pose), TimedPose(duration_s, pose)])


def load_json_pose_path(
    path: Path,
    *,
    align_to_pose: Sequence[float],
    start_frame: int,
    end_frame: int | None,
    rate_hz_override: float | None,
    speed_scale: float,
) -> PosePath:
    """Read legacy JSON trajectory and align first-frame translation/orientation to the planned pose."""

    with path.open(encoding="utf-8") as f:
        data = json.load(f)
    samples = data.get("samples", [])
    if not isinstance(samples, list) or not samples:
        raise ValueError(f"trajectory has no samples: {path}")

    start_frame = max(0, min(start_frame, len(samples) - 1))
    end_frame = (
        len(samples) if end_frame is None else max(start_frame + 1, min(end_frame, len(samples)))
    )
    selected = samples[start_frame:end_frame]

    raw_poses: list[list[float]] = []
    for sample in selected:
        pos = [float(v) for v in sample.get("position", [0.0, 0.0, 0.0])[:3]]
        quat = normalize_quat(sample.get("quaternion", [0.0, 0.0, 0.0, 1.0])[:4])
        raw_poses.append(pos + quat)

    first = raw_poses[0]
    align_to_pose = list(align_to_pose[:7])
    trans_bias = [align_to_pose[i] - first[i] for i in range(3)]
    quat_bias = quat_multiply(align_to_pose[3:7], quat_conjugate(first[3:7]))

    rate_hz = float(rate_hz_override or data.get("rate_hz", 50.0) or 50.0)
    rate_hz = max(1.0, rate_hz)
    speed_scale = max(1e-3, speed_scale)

    waypoints: list[TimedPose] = []
    for idx, raw_pose in enumerate(raw_poses):
        pos = [raw_pose[i] + trans_bias[i] for i in range(3)]
        quat = quat_multiply(quat_bias, raw_pose[3:7])
        waypoints.append(TimedPose((idx / rate_hz) * speed_scale, pos + quat))

    if len(waypoints) == 1:
        waypoints.append(TimedPose((1.0 / rate_hz) * speed_scale, list(waypoints[0].pose)))
    return PosePath(waypoints)


def fixed_delta_pose_path(
    start: Sequence[float],
    *,
    delta_xyz: Sequence[float],
    duration_s: float,
) -> PosePath:
    end = list(start[:7])
    for idx in range(3):
        end[idx] += float(delta_xyz[idx])
    return linear_pose_path(start, end, duration_s)


def observation_values(
    snapshot: ObservationSnapshot | None,
    *,
    state_kind: str,
    value_len: int,
) -> list[float] | None:
    if snapshot is None:
        return None
    for robot in snapshot.robots.values():
        if robot.state_kind == state_kind:
            values = [float(v) for v in robot.values[:value_len]]
            if len(values) < value_len:
                values.extend([0.0] * (value_len - len(values)))
            return values
    return None


def observation_timestamp_us(snapshot: ObservationSnapshot | None) -> int | None:
    if snapshot is None:
        return None
    for robot in snapshot.robots.values():
        timestamp_us = getattr(robot, "timestamp_us", None)
        if timestamp_us is not None:
            return int(timestamp_us)
    return None


def classify_command_values(
    args: argparse.Namespace,
    target: ManifestActionTarget,
    values: Sequence[float],
    commands: dict[str, Any],
) -> None:
    item = {
        "target": describe_target(target),
        "values": [float(v) for v in values],
    }
    commands.setdefault("targets", []).append(item)
    if target_is_pose(target, args.arm_channel):
        commands["pose"] = item["values"][:7]
    elif target_is_joint(target, args.arm_channel):
        commands["joints"] = item["values"][: len(args.home_joints)]
    elif target_is_gripper(target, args.gripper_channel):
        commands["gripper"] = item["values"][: max(1, target.value_len)]


def record_stage_tick(
    args: argparse.Namespace,
    *,
    stage: StagePlan,
    tick: int,
    elapsed_s: float,
    snapshot: ObservationSnapshot | None,
    commands: dict[str, Any],
) -> None:
    recorder = getattr(args, "_trajectory_recorder", None)
    if recorder is None or not recorder.enabled:
        return
    observed_pose = observation_values(snapshot, state_kind=POSE_STATE_KIND, value_len=7)
    observed_joints = observation_values(
        snapshot,
        state_kind=JOINT_STATE_KIND,
        value_len=len(args.home_joints),
    )
    observed_gripper = observation_values(snapshot, state_kind=GRIPPER_STATE_KIND, value_len=1)
    pose_error_record = None
    if observed_pose is not None and commands.get("pose") is not None:
        pos_error_m, rot_error_deg = pose_error(observed_pose, commands["pose"])
        pose_error_record = {
            "position_m": pos_error_m,
            "orientation_deg": rot_error_deg,
        }
    recorder.write(
        {
            "type": "tick",
            "stage": stage.name,
            "stage_description": stage.description,
            "stage_elapsed_s": elapsed_s,
            "stage_duration_s": stage.duration_s,
            "tick": tick,
            "snapshot_timestamp_us": observation_timestamp_us(snapshot),
            "command": commands,
            "observed": {
                "pose": observed_pose,
                "joints": observed_joints,
                "gripper": observed_gripper,
            },
            "pose_error": pose_error_record,
        }
    )


def fit_values(values: Sequence[float], value_len: int) -> list[float]:
    value_len = max(1, int(value_len))
    out = [float(v) for v in values[:value_len]]
    if len(out) < value_len:
        out.extend([0.0] * (value_len - len(out)))
    return out


def target_is_pose(target: ManifestActionTarget, arm_channel: str) -> bool:
    return target.channel == arm_channel and target.state_kind == POSE_STATE_KIND


def target_is_joint(target: ManifestActionTarget, arm_channel: str) -> bool:
    return target.channel == arm_channel and target.state_kind == JOINT_STATE_KIND


def target_is_gripper(target: ManifestActionTarget, gripper_channel: str) -> bool:
    if target.state_kind != GRIPPER_STATE_KIND:
        return False
    if gripper_channel in {"", "auto", "*"}:
        return True
    return target.channel == gripper_channel


def describe_target(target: ManifestActionTarget) -> str:
    return (
        f"name={target.name!r} channel={target.channel!r} "
        f"state_kind={target.state_kind!r} value_len={target.value_len}"
    )


def resolve_handle_pose(args: argparse.Namespace, reference_pose: Sequence[float]) -> list[float]:
    """Currently uses a fixed point; replace with GT handle pose from door frame, door state, and six-DOF platform state."""

    # TODO: integrate door-frame calibration and six-DOF platform pose; compute handle_pos / grasp_quat dynamically.
    base_quat = normalize_quat(args.grasp_quat or reference_pose[3:7])
    grasp_quat = apply_quat_delta(
        base_quat,
        axis=args.gripper_align_axis,
        angle_deg=args.gripper_align_deg,
        frame=args.gripper_align_frame,
    )

    return [float(v) for v in args.handle_pos] + grasp_quat


def build_stages(
    args: argparse.Namespace,
    *,
    initial_pose: Sequence[float],
    initial_joints: Sequence[float],
) -> list[StagePlan]:
    home_pose = list(initial_pose[:7]) if args.use_current_as_home else list(args.home_pose[:7])
    home_joints = list(args.home_joints)
    grasp_pose = resolve_handle_pose(args, home_pose)
    approach_dir = normalize_vector(quat_rotate_vector(grasp_pose[3:7], [1.0, 0.0, 0.0]))

    pre_grasp_pose = list(grasp_pose)
    for idx in range(3):
        pre_grasp_pose[idx] -= args.pre_grasp_dist * approach_dir[idx]

    rotated_pose = list(grasp_pose)
    rotated_pose[3:7] = apply_quat_delta(
        grasp_pose[3:7],
        axis=args.handle_rotate_axis,
        angle_deg=args.handle_rotate_deg,
        frame=args.handle_rotate_frame,
    )

    stages: list[StagePlan] = []
    stages.append(
        StagePlan(
            name="open_gripper",
            description="open gripper before moving the arm",
            duration_s=args.open_gripper_duration,
            pose_path=hold_pose_path(initial_pose, args.open_gripper_duration),
            joint_path=JointPath(
                list(initial_joints), list(initial_joints), args.open_gripper_duration
            ),
            gripper_start_m=args.gripper_open,
            gripper_end_m=args.gripper_open,
        )
    )
    stages.append(
        StagePlan(
            name="home",
            description="move to initial/home pose or joint position",
            duration_s=args.home_duration,
            pose_path=linear_pose_path(initial_pose, home_pose, args.home_duration),
            joint_path=JointPath(list(initial_joints), home_joints, args.home_duration),
            gripper_start_m=args.gripper_open,
            gripper_end_m=args.gripper_open,
        )
    )
    stages.append(
        StagePlan(
            name="pre_grasp",
            description="move from home to pre-grasp pose",
            duration_s=args.pre_grasp_duration,
            pose_path=linear_pose_path(home_pose, pre_grasp_pose, args.pre_grasp_duration),
            joint_path=None,
            gripper_start_m=args.gripper_open,
            gripper_end_m=args.gripper_open,
        )
    )
    stages.append(
        StagePlan(
            name="grasp",
            description="linear approach from pre-grasp to handle grasp pose",
            duration_s=args.grasp_duration,
            pose_path=linear_pose_path(pre_grasp_pose, grasp_pose, args.grasp_duration),
            joint_path=None,
            gripper_start_m=args.gripper_open,
            gripper_end_m=args.gripper_open,
        )
    )
    stages.append(
        StagePlan(
            name="close_gripper",
            description="close gripper while holding grasp pose",
            duration_s=args.close_gripper_duration,
            pose_path=hold_pose_path(grasp_pose, args.close_gripper_duration),
            joint_path=None,
            gripper_start_m=args.gripper_open,
            gripper_end_m=args.gripper_closed,
        )
    )
    stages.append(
        StagePlan(
            name="rotate_handle",
            description="twist handle by rotating end-effector orientation",
            duration_s=args.rotate_duration,
            pose_path=linear_pose_path(grasp_pose, rotated_pose, args.rotate_duration),
            joint_path=None,
            gripper_start_m=args.gripper_closed,
            gripper_end_m=args.gripper_closed,
        )
    )

    current_pose = rotated_pose
    if args.open_trajectory:
        open_path = load_json_pose_path(
            Path(args.open_trajectory),
            align_to_pose=current_pose,
            start_frame=args.open_start_frame,
            end_frame=args.open_end_frame,
            rate_hz_override=args.trajectory_rate_hz,
            speed_scale=args.trajectory_speed_scale,
        )
    else:
        open_path = fixed_delta_pose_path(
            current_pose,
            delta_xyz=args.open_delta,
            duration_s=args.open_duration,
        )
    current_pose = open_path.end
    stages.append(
        StagePlan(
            name="open_trajectory",
            description="play recorded/fallback opening trajectory",
            duration_s=open_path.duration_s,
            pose_path=open_path,
            joint_path=None,
            gripper_start_m=args.gripper_closed,
            gripper_end_m=args.gripper_closed,
        )
    )

    stages.append(
        StagePlan(
            name="sixdof_assist_placeholder",
            description="placeholder for door-angle check and 6-DOF platform assist",
            duration_s=args.assist_placeholder_duration,
            pose_path=hold_pose_path(current_pose, args.assist_placeholder_duration),
            joint_path=None,
            gripper_start_m=args.gripper_closed,
            gripper_end_m=args.gripper_closed,
        )
    )

    if args.return_trajectory:
        return_path = load_json_pose_path(
            Path(args.return_trajectory),
            align_to_pose=current_pose,
            start_frame=args.return_start_frame,
            end_frame=args.return_end_frame,
            rate_hz_override=args.trajectory_rate_hz,
            speed_scale=args.trajectory_speed_scale,
        )
    else:
        return_path = linear_pose_path(current_pose, grasp_pose, args.return_duration)
    current_pose = return_path.end
    stages.append(
        StagePlan(
            name="return_trajectory",
            description="play recorded/fallback trajectory back to handle",
            duration_s=return_path.duration_s,
            pose_path=return_path,
            joint_path=None,
            gripper_start_m=args.gripper_closed,
            gripper_end_m=args.gripper_closed,
        )
    )

    stages.append(
        StagePlan(
            name="release_gripper",
            description="open gripper before retreat",
            duration_s=args.release_gripper_duration,
            pose_path=hold_pose_path(current_pose, args.release_gripper_duration),
            joint_path=None,
            gripper_start_m=args.gripper_closed,
            gripper_end_m=args.gripper_open,
        )
    )
    stages.append(
        StagePlan(
            name="retreat_home",
            description="retreat arm to initial/home pose or joint position",
            duration_s=args.retreat_duration,
            pose_path=linear_pose_path(current_pose, home_pose, args.retreat_duration),
            joint_path=JointPath(home_joints, home_joints, args.retreat_duration),
            gripper_start_m=args.gripper_open,
            gripper_end_m=args.gripper_open,
        )
    )
    return stages


def filter_stages(args: argparse.Namespace, stages: list[StagePlan]) -> list[StagePlan]:
    by_name = {stage.name: stage for stage in stages}
    if args.only_stage:
        return [by_name[args.only_stage]]
    start_idx = STAGE_ORDER.index(args.start_at) if args.start_at else 0
    stop_idx = STAGE_ORDER.index(args.stop_after) if args.stop_after else len(STAGE_ORDER) - 1
    if start_idx > stop_idx:
        raise ValueError("--start-at must not be after --stop-after")
    allowed = set(STAGE_ORDER[start_idx : stop_idx + 1])
    return [stage for stage in stages if stage.name in allowed]


def plan_summary(stages: Sequence[StagePlan]) -> list[dict[str, Any]]:
    out = []
    for stage in stages:
        item: dict[str, Any] = {
            "name": stage.name,
            "duration_s": round(stage.duration_s, 4),
            "description": stage.description,
            "gripper_start_m": stage.gripper_start_m,
            "gripper_end_m": stage.gripper_end_m,
        }
        if stage.pose_path is not None:
            item["pose_start"] = [round(v, 5) for v in stage.pose_path.start]
            item["pose_end"] = [round(v, 5) for v in stage.pose_path.end]
        if stage.joint_path is not None:
            item["joint_start"] = [round(v, 5) for v in stage.joint_path.start]
            item["joint_end"] = [round(v, 5) for v in stage.joint_path.end]
        out.append(item)
    return out


async def connect(args: argparse.Namespace) -> Client:
    from rollio_policy_client import Client

    if args.transport == "websocket":
        return await Client.connect(
            transport="websocket",
            url=args.url,
            report_latency=args.report_latency,
            latency_report_period_s=args.latency_report_period,
        )
    return await Client.connect(
        transport="iceoryx2",
        bus_root=args.bus_root,
        manifest_timeout_s=args.manifest_timeout,
        report_latency=args.report_latency,
        latency_report_period_s=args.latency_report_period,
    )


async def first_snapshot(
    client: Client,
    *,
    hz: float,
    decode_images: bool,
    timeout_s: float,
) -> ObservationSnapshot | None:
    snapshots = client.snapshot(hz=hz, decode_images=decode_images)
    try:
        return await asyncio.wait_for(snapshots.__anext__(), timeout=timeout_s)
    except StopAsyncIteration:
        return None
    except TimeoutError:
        return None
    finally:
        await snapshots.aclose()


def make_stage_policy(
    args: argparse.Namespace,
    stage: StagePlan,
    *,
    fallback_pose: Sequence[float],
    fallback_joints: Sequence[float],
):
    def policy(
        snapshot: ObservationSnapshot,
        target: ManifestActionTarget,
        elapsed_s: float,
    ) -> list[float]:
        return stage_action_values(
            args,
            stage,
            target,
            elapsed_s,
            fallback_pose=fallback_pose,
            fallback_joints=fallback_joints,
            snapshot=snapshot,
        )

    return policy


def stage_action_values(
    args: argparse.Namespace,
    stage: StagePlan,
    target: ManifestActionTarget,
    elapsed_s: float,
    *,
    fallback_pose: Sequence[float],
    fallback_joints: Sequence[float],
    snapshot: ObservationSnapshot | None,
) -> list[float]:
    if target_is_pose(target, args.arm_channel):
        return fit_values(stage.pose_at(elapsed_s, fallback_pose), target.value_len)
    if target_is_joint(target, args.arm_channel):
        return fit_values(stage.joints_at(elapsed_s, fallback_joints), target.value_len)
    if target_is_gripper(target, args.gripper_channel):
        values = [0.0] * max(target.value_len, 1)
        values[0] = stage.gripper_at(elapsed_s)
        return values

    # Unselected action targets are still iterated by run_actions; keep safe defaults here.
    observed = observation_values(
        snapshot,
        state_kind=target.state_kind,
        value_len=max(target.value_len, 1),
    )
    if observed is not None:
        return observed
    if target.state_kind == POSE_STATE_KIND:
        return fit_values(fallback_pose, target.value_len)
    if target.state_kind == JOINT_STATE_KIND:
        return fit_values(fallback_joints, target.value_len)
    if target.state_kind == GRIPPER_STATE_KIND:
        values = [0.0] * max(target.value_len, 1)
        values[0] = args.gripper_open
        return values
    return [0.0] * max(target.value_len, 1)


def manifest_has_target(
    targets: Sequence[ManifestActionTarget],
    *,
    channel: str,
    state_kind: str,
) -> bool:
    return any(target.channel == channel and target.state_kind == state_kind for target in targets)


def manifest_has_gripper_target(
    targets: Sequence[ManifestActionTarget],
    *,
    gripper_channel: str,
) -> bool:
    return any(target_is_gripper(target, gripper_channel) for target in targets)


def validate_manifest(args: argparse.Namespace, client: Client) -> None:
    targets = client.action_targets
    # action_targets lists target types the policy client can send (currently end-effector pose only).
    print("action targets:")
    for target in targets:
        print(f"  - {describe_target(target)}")

    observations = client.manifest.observations
    print("observations:")
    if observations:
        for obs in observations:
            if getattr(obs, "kind", None) == "robot_state":  # robot state
                print(
                    "  - "
                    f"device={obs.device!r} channel={obs.channel_type!r} "
                    f"state_kind={obs.state_kind!r} topic={obs.topic!r} "
                    f"value_len={obs.value_len}"
                )
            else:
                print(  # other kinds, e.g. camera
                    "  - "
                    f"device={obs.device!r} channel={obs.channel_type!r} "
                    f"kind={obs.kind!r} topic={obs.topic!r}"
                )
    else:
        print(
            "  - none; stage execution waits for at least one observation, "
            "so execution will not start until the cmd device streams observations"
        )

    has_pose = manifest_has_target(targets, channel=args.arm_channel, state_kind=POSE_STATE_KIND)
    has_joint = manifest_has_target(targets, channel=args.arm_channel, state_kind=JOINT_STATE_KIND)
    has_gripper = manifest_has_gripper_target(targets, gripper_channel=args.gripper_channel)

    if not has_pose and not has_joint:
        raise RuntimeError(
            f"manifest has no arm target for channel={args.arm_channel!r}; "
            f"expected {POSE_STATE_KIND!r} or {JOINT_STATE_KIND!r}"
        )
    if not has_pose:
        print(
            "warning: selected arm channel has no end_effector_pose target; "
            "cartesian open-door stages will only affect joint_position if available"
        )
    if not has_gripper:
        print(
            f"warning: manifest has no gripper target "
            f"channel={args.gripper_channel!r}, state_kind={GRIPPER_STATE_KIND!r}; "
            "gripper open/close stages will be no-ops"
        )


def stage_end_pose(stage: StagePlan, fallback_pose: Sequence[float]) -> list[float]:
    if stage.pose_path is None:
        return list(fallback_pose[:7])
    return stage.pose_path.end


def stage_end_joints(stage: StagePlan, fallback_joints: Sequence[float]) -> list[float]:
    if stage.joint_path is None:
        return list(fallback_joints)
    return list(stage.joint_path.end)


def should_wait_reached(args: argparse.Namespace, stage: StagePlan) -> bool:
    return bool(args.wait_reached) and stage.name not in set(args.skip_reached_stage)


def reached_error_message(
    args: argparse.Namespace,
    stage: StagePlan,
    snapshot: ObservationSnapshot | None,
    *,
    target_pose: Sequence[float],
    target_joints: Sequence[float],
) -> tuple[bool, str]:
    actual_pose = observation_values(snapshot, state_kind=POSE_STATE_KIND, value_len=7)
    actual_joints = observation_values(
        snapshot,
        state_kind=JOINT_STATE_KIND,
        value_len=len(target_joints),
    )

    if stage.pose_path is not None and actual_pose is not None:
        pos_error_m, rot_error_deg = pose_error(actual_pose, target_pose)
        reached = (
            pos_error_m <= args.pose_position_tolerance_m
            and rot_error_deg <= args.pose_orientation_tolerance_deg
        )
        return (
            reached,
            "pose_error="
            f"{pos_error_m:.4f}m/{rot_error_deg:.2f}deg "
            "limits="
            f"{args.pose_position_tolerance_m:.4f}m/"
            f"{args.pose_orientation_tolerance_deg:.2f}deg",
        )
    if stage.joint_path is not None and actual_joints is not None:
        joint_error_rad = max_abs_delta(actual_joints, target_joints)
        reached = joint_error_rad <= args.joint_tolerance_rad
        return (
            reached,
            f"joint_error={joint_error_rad:.4f}rad limit={args.joint_tolerance_rad:.4f}rad",
        )
    if stage.pose_path is not None:
        return False, "no end_effector_pose observation yet"
    if stage.joint_path is not None:
        return False, "no joint_position observation yet"
    return True, "stage has no arm target"


async def wait_until_stage_reached(
    client: Client,
    args: argparse.Namespace,
    stage: StagePlan,
    *,
    fallback_pose: Sequence[float],
    fallback_joints: Sequence[float],
) -> None:
    if not should_wait_reached(args, stage):
        return

    target_pose = stage_end_pose(stage, fallback_pose)
    target_joints = stage_end_joints(stage, fallback_joints)
    if stage.pose_path is None and stage.joint_path is None:
        return

    print(
        f"waiting for {stage.name!r} target "
        f"(timeout={args.wait_reached_timeout_s:.3f}s, settle={args.wait_reached_settle_s:.3f}s)"
    )
    snapshots = client.snapshot(hz=args.action_hz, decode_images=args.decode_images)
    deadline = time.monotonic() + max(0.0, args.wait_reached_timeout_s)
    stable_since: float | None = None
    last_message = "no snapshot checked yet"
    try:
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                break
            try:
                snapshot = await asyncio.wait_for(snapshots.__anext__(), timeout=remaining)
            except StopAsyncIteration:
                break
            except TimeoutError:
                break

            for target in client.action_targets:
                await client.publish_action(
                    target,
                    values=stage_action_values(
                        args,
                        stage,
                        target,
                        stage.duration_s,
                        fallback_pose=fallback_pose,
                        fallback_joints=fallback_joints,
                        snapshot=snapshot,
                    ),
                    source=snapshot,
                )

            now = time.monotonic()
            reached, last_message = reached_error_message(
                args,
                stage,
                snapshot,
                target_pose=target_pose,
                target_joints=target_joints,
            )
            if reached:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= args.wait_reached_settle_s:
                    print(f"target reached: {stage.name} ({last_message})")
                    return
            else:
                stable_since = None
    finally:
        await snapshots.aclose()

    raise RuntimeError(f"stage {stage.name!r} did not reach target: {last_message}")


async def execute_stage_run_actions(
    client: Client,
    args: argparse.Namespace,
    stage: StagePlan,
    *,
    fallback_pose: Sequence[float],
    fallback_joints: Sequence[float],
) -> int:
    print(f"stage start: {stage.name} ({stage.duration_s:.3f}s) - {stage.description}")
    started = time.monotonic()
    try:
        sent = await asyncio.wait_for(
            client.run_actions(
                make_stage_policy(
                    args,
                    stage,
                    fallback_pose=fallback_pose,
                    fallback_joints=fallback_joints,
                ),
                hz=args.action_hz,
                decode_images=args.decode_images,
                duration=max(stage.duration_s, 1.0 / args.action_hz),
            ),
            timeout=max(stage.duration_s, 1.0 / args.action_hz) + args.stage_timeout_margin,
        )
    except TimeoutError as exc:
        raise RuntimeError(
            f"stage {stage.name!r} timed out before run_actions returned. "
            "Most likely no observation frames arrived; Client.run_actions starts "
            "only after the cmd WebSocket/iceoryx2 stream emits at least one observation. "
            "Check the config's [[devices.observations]] and whether the observed "
            "camera/robot topics are publishing."
        ) from exc
    print(f"stage done: {stage.name}, actions={sent}, elapsed={time.monotonic() - started:.3f}s")
    return sent


async def execute_stage_publish_action(
    client: Client,
    args: argparse.Namespace,
    stage: StagePlan,
    *,
    fallback_pose: Sequence[float],
    fallback_joints: Sequence[float],
) -> int:
    print(f"stage start: {stage.name} ({stage.duration_s:.3f}s) - {stage.description}")
    snapshots = client.snapshot(hz=args.action_hz, decode_images=args.decode_images)
    started = time.monotonic()
    sent = 0
    ticks = 0
    try:
        try:
            snapshot = await asyncio.wait_for(
                snapshots.__anext__(),
                timeout=args.stage_timeout_margin,
            )
        except (StopAsyncIteration, TimeoutError) as exc:
            raise RuntimeError(
                f"stage {stage.name!r} could not start publishing actions because "
                "no observation snapshot arrived. Check observed robot/camera topics."
            ) from exc

        stage_duration_s = max(stage.duration_s, 1.0 / args.action_hz)
        stage_started = time.monotonic()
        while True:
            elapsed_s = min(stage.duration_s, time.monotonic() - stage_started)
            commands: dict[str, Any] = {}
            for target in client.action_targets:
                values = stage_action_values(
                    args,
                    stage,
                    target,
                    elapsed_s,
                    fallback_pose=fallback_pose,
                    fallback_joints=fallback_joints,
                    snapshot=snapshot,
                )
                classify_command_values(args, target, values, commands)
                await client.publish_action(
                    target,
                    values=values,
                    source=snapshot,
                )
                sent += 1
            record_stage_tick(
                args,
                stage=stage,
                tick=ticks,
                elapsed_s=elapsed_s,
                snapshot=snapshot,
                commands=commands,
            )
            ticks += 1

            if time.monotonic() - stage_started >= stage_duration_s:
                break

            try:
                snapshot = await asyncio.wait_for(
                    snapshots.__anext__(),
                    timeout=args.stage_timeout_margin,
                )
            except (StopAsyncIteration, TimeoutError) as exc:
                raise RuntimeError(
                    f"stage {stage.name!r} stopped before completion because "
                    "the observation snapshot stream ended or timed out."
                ) from exc
    finally:
        await snapshots.aclose()

    print(
        f"stage done: {stage.name}, actions={sent}, ticks={ticks}, "
        f"elapsed={time.monotonic() - started:.3f}s"
    )
    return sent


async def execute_stage(
    client: Client,
    args: argparse.Namespace,
    stage: StagePlan,
    *,
    fallback_pose: Sequence[float],
    fallback_joints: Sequence[float],
) -> int:
    if args.execution_mode == "run-actions":
        return await execute_stage_run_actions(
            client,
            args,
            stage,
            fallback_pose=fallback_pose,
            fallback_joints=fallback_joints,
        )
    return await execute_stage_publish_action(
        client,
        args,
        stage,
        fallback_pose=fallback_pose,
        fallback_joints=fallback_joints,
    )


def make_hold_final_stage(
    *,
    pose: Sequence[float],
    joints: Sequence[float],
    gripper_m: float,
    duration_s: float,
) -> StagePlan:
    return StagePlan(
        name="hold_final",
        description="keep publishing the final target so the leader does not go stale",
        duration_s=duration_s,
        pose_path=hold_pose_path(pose, duration_s),
        joint_path=JointPath(list(joints), list(joints), duration_s),
        gripper_start_m=gripper_m,
        gripper_end_m=gripper_m,
    )


def make_return_home_stage(
    args: argparse.Namespace,
    *,
    pose: Sequence[float],
    joints: Sequence[float],
    home_pose: Sequence[float],
    home_joints: Sequence[float],
    gripper_m: float,
) -> StagePlan:
    return StagePlan(
        name="return_home_on_exit",
        description="debug cleanup: move back to this run's home before stopping",
        duration_s=args.retreat_duration,
        pose_path=linear_pose_path(pose, home_pose, args.retreat_duration),
        joint_path=JointPath(list(joints), list(home_joints), args.retreat_duration),
        gripper_start_m=gripper_m,
        gripper_end_m=args.gripper_open,
    )


async def execute_stage_with_sixdof_return(
    client: Client,
    args: argparse.Namespace,
    station: StationIpc | None,
    assist_state: SixdofAssistState,
    stage: StagePlan,
    *,
    fallback_pose: Sequence[float],
    fallback_joints: Sequence[float],
) -> int:
    return_task: asyncio.Task[bool] | None = None
    if (
        station is not None
        and stage.name in {"retreat_home", "return_home_on_exit"}
        and assist_state.has_motion()
    ):
        return_task = asyncio.create_task(
            asyncio.to_thread(station.return_sixdof, args, assist_state)
        )
    try:
        return await execute_stage(
            client,
            args,
            stage,
            fallback_pose=fallback_pose,
            fallback_joints=fallback_joints,
        )
    finally:
        if return_task is not None:
            await return_task


async def run(args: argparse.Namespace) -> None:
    if args.action_hz <= 0.0:
        raise ValueError("--action-hz must be positive")
    if args.station_ack_timeout_s <= 0.0:
        raise ValueError("--station-ack-timeout-s must be positive")
    if args.open_gripper_duration <= 0.0:
        raise ValueError("--open-gripper-duration must be positive")
    if args.wait_reached:
        if args.wait_reached_timeout_s <= 0.0:
            raise ValueError("--wait-reached-timeout-s must be positive")
        if args.wait_reached_settle_s < 0.0:
            raise ValueError("--wait-reached-settle-s must be non-negative")
        if args.joint_tolerance_rad <= 0.0:
            raise ValueError("--joint-tolerance-rad must be positive")
        if args.pose_position_tolerance_m <= 0.0:
            raise ValueError("--pose-position-tolerance-m must be positive")
        if args.pose_orientation_tolerance_deg <= 0.0:
            raise ValueError("--pose-orientation-tolerance-deg must be positive")
    if args.enable_sixdof_assist:
        if args.door_target_angle_deg <= 0.0:
            raise ValueError("--door-target-angle-deg must be positive")
        if args.sixdof_step_mm <= 0.0:
            raise ValueError("--sixdof-step-mm must be positive")
        if args.sixdof_step_ms <= 0:
            raise ValueError("--sixdof-step-ms must be positive")
        if args.sixdof_max_forward_mm <= 0.0:
            raise ValueError("--sixdof-max-forward-mm must be positive")
        if args.sixdof_assist_timeout_s <= 0.0:
            raise ValueError("--sixdof-assist-timeout-s must be positive")

    if args.dry_run:
        initial_pose = list(args.home_pose)
        initial_joints = list(args.home_joints)
        stages = filter_stages(
            args, build_stages(args, initial_pose=initial_pose, initial_joints=initial_joints)
        )
        preview_stages = list(stages)
        fallback_pose = list(initial_pose[:7])
        fallback_joints = list(initial_joints)
        fallback_gripper = args.gripper_open
        for stage in stages:
            fallback_pose = stage_end_pose(stage, fallback_pose)
            fallback_joints = stage_end_joints(stage, fallback_joints)
            fallback_gripper = stage.gripper_end_m
        if args.hold_final_s > 0.0:
            hold_stage = make_hold_final_stage(
                pose=fallback_pose,
                joints=fallback_joints,
                gripper_m=fallback_gripper,
                duration_s=args.hold_final_s,
            )
            preview_stages.append(hold_stage)
        if args.return_home_on_exit and (not stages or stages[-1].name != "retreat_home"):
            preview_stages.append(
                make_return_home_stage(
                    args,
                    pose=fallback_pose,
                    joints=fallback_joints,
                    home_pose=initial_pose,
                    home_joints=initial_joints,
                    gripper_m=fallback_gripper,
                )
            )
        print(json.dumps(plan_summary(preview_stages), ensure_ascii=False, indent=2))
        return

    station: StationIpc | None = None
    station_fsm_enabled = bool(args.use_station_fsm or args.enable_sixdof_assist)
    normal_complete = False
    client = await connect(args)
    recorder = TrajectoryRecorder(args.record_trajectory_jsonl)
    args._trajectory_recorder = recorder
    try:
        if recorder.enabled:
            if args.execution_mode != "publish-action":
                print("warning: --record-trajectory-jsonl only records manual publish-action ticks")
            print(f"recording trajectory debug JSONL: {recorder.path}")
            recorder.write(
                {
                    "type": "run_start",
                    "action_hz": args.action_hz,
                    "execution_mode": args.execution_mode,
                    "transport": args.transport,
                    "url": args.url if args.transport == "websocket" else None,
                    "bus_root": args.bus_root if args.transport == "iceoryx2" else None,
                    "handle_pos": [float(v) for v in args.handle_pos],
                    "gripper_align_deg": args.gripper_align_deg,
                    "gripper_align_frame": args.gripper_align_frame,
                    "handle_rotate_deg": args.handle_rotate_deg,
                    "handle_rotate_frame": args.handle_rotate_frame,
                }
            )
        if station_fsm_enabled or args.enable_sixdof_assist:
            station = StationIpc(args)
        if station_fsm_enabled and station is not None:
            station.ensure_executing(force_abort=args.station_fsm_force_abort)

        print(
            f"connected: device={client.manifest.device_name!r}, bus_root={client.manifest.bus_root!r}"
        )
        validate_manifest(args, client)

        initial_pose = list(args.home_pose)
        initial_joints = list(args.home_joints)
        if args.use_observed_initial:
            # WebSocket transport uses a single connection with sequential receive.
            # Prefetching an observation here may consume the first frame before run_actions
            # starts, so this is off by default; enable only when the first segment must be
            # planned from the current observed pose.
            snapshot = await first_snapshot(
                client,
                hz=args.action_hz,
                decode_images=args.decode_images,
                timeout_s=args.first_snapshot_timeout,
            )
            observed_pose = observation_values(snapshot, state_kind=POSE_STATE_KIND, value_len=7)
            observed_joints = observation_values(
                snapshot,
                state_kind=JOINT_STATE_KIND,
                value_len=len(args.home_joints),
            )
            initial_pose = observed_pose or initial_pose
            initial_joints = observed_joints or initial_joints

            if observed_pose is None:
                print("warning: no observed end_effector_pose; using --home-pose as initial pose")
            if observed_joints is None:
                print("warning: no observed joint_position; using --home-joints as initial joints")
        else:
            print(
                "using --home-pose/--home-joints as initial values; no observation is pre-consumed"
            )

        stages = filter_stages(
            args, build_stages(args, initial_pose=initial_pose, initial_joints=initial_joints)
        )
        run_home_pose = (
            list(initial_pose[:7]) if args.use_current_as_home else list(args.home_pose[:7])
        )
        run_home_joints = list(args.home_joints)
        print("planned stages:")
        stage_summary = plan_summary(stages)
        for item in stage_summary:
            print(f"  - {item['name']}: {item['duration_s']}s, {item['description']}")
        recorder.write(
            {
                "type": "plan",
                "initial_pose": [float(v) for v in initial_pose[:7]],
                "initial_joints": [float(v) for v in initial_joints],
                "stages": stage_summary,
            }
        )

        fallback_pose = list(initial_pose[:7])
        fallback_joints = list(initial_joints)
        fallback_gripper = args.gripper_open
        assist_state = SixdofAssistState()
        total_actions = 0
        for stage in stages:
            if args.prompt_between_stages:
                input(f"Press Enter to execute stage {stage.name!r}: {stage.description} ...")
            sent = await execute_stage_with_sixdof_return(
                client,
                args,
                station,
                assist_state,
                stage,
                fallback_pose=fallback_pose,
                fallback_joints=fallback_joints,
            )
            total_actions += sent
            await wait_until_stage_reached(
                client,
                args,
                stage,
                fallback_pose=fallback_pose,
                fallback_joints=fallback_joints,
            )
            fallback_pose = stage_end_pose(stage, fallback_pose)
            fallback_joints = stage_end_joints(stage, fallback_joints)
            fallback_gripper = stage.gripper_end_m

            if stage.name == "sixdof_assist_placeholder":
                if args.enable_sixdof_assist:
                    if station is None:
                        raise RuntimeError("sixdof assist requires station IPC")
                    ok = await asyncio.to_thread(station.assist_sequential, args, assist_state)
                    if not ok:
                        print("warning: sixdof assist did not reach target door angle; continuing")
                else:
                    print("sixdof assist disabled; treating door-open check as complete")

        if args.hold_final_s > 0.0:
            hold_stage = make_hold_final_stage(
                pose=fallback_pose,
                joints=fallback_joints,
                gripper_m=fallback_gripper,
                duration_s=args.hold_final_s,
            )
            sent = await execute_stage_with_sixdof_return(
                client,
                args,
                station,
                assist_state,
                hold_stage,
                fallback_pose=fallback_pose,
                fallback_joints=fallback_joints,
            )
            total_actions += sent

        if args.return_home_on_exit and (not stages or stages[-1].name != "retreat_home"):
            return_stage = make_return_home_stage(
                args,
                pose=fallback_pose,
                joints=fallback_joints,
                home_pose=run_home_pose,
                home_joints=run_home_joints,
                gripper_m=fallback_gripper,
            )
            sent = await execute_stage_with_sixdof_return(
                client,
                args,
                station,
                assist_state,
                return_stage,
                fallback_pose=fallback_pose,
                fallback_joints=fallback_joints,
            )
            total_actions += sent
            await wait_until_stage_reached(
                client,
                args,
                return_stage,
                fallback_pose=fallback_pose,
                fallback_joints=fallback_joints,
            )

        print(f"done: {len(stages)} stages, {total_actions} actions")
        recorder.write({"type": "run_done", "stages": len(stages), "actions": total_actions})
        normal_complete = True
    finally:
        if station is not None and station_fsm_enabled:
            try:
                if normal_complete:
                    station.finish_to_idle()
                else:
                    station.abort_to_idle()
            except Exception as exc:
                print(f"warning: station FSM cleanup failed: {exc}")
        recorder.close()
        await client.close()


def parse_float_list(values: Sequence[str], expected: int, name: str) -> list[float]:
    if len(values) != expected:
        raise argparse.ArgumentTypeError(f"{name} requires {expected} values")
    return [float(v) for v in values]


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Deterministic open-door planner that sends policy actions via Rollio",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--transport", choices=("websocket", "iceoryx2"), required=True)
    parser.add_argument("--url", default="ws://192.168.31.143:9100")
    parser.add_argument("--bus-root", default="policy_cmd")
    parser.add_argument("--manifest-timeout", type=float, default=5.0)
    parser.add_argument("--action-hz", type=float, default=50.0)
    parser.add_argument(
        "--execution-mode",
        choices=("publish-action", "run-actions"),
        default="publish-action",
        help="stage execution backend; publish-action manually publishes each target per tick",
    )
    parser.add_argument(
        "--use-station-fsm",
        action="store_true",
        help="drive station device FSM IDLE->EXECUTING before the run and back to IDLE after",
    )
    parser.add_argument(
        "--station-fsm-force-abort",
        action="store_true",
        help="if station FSM is busy before start, ABORT it to IDLE before starting",
    )
    parser.add_argument("--station-ack-timeout-s", type=float, default=5.0)
    parser.add_argument("--first-snapshot-timeout", type=float, default=5.0)
    add_task_config_arguments(parser)
    parser.add_argument(
        "--use-observed-initial",
        action="store_true",
        help="prefetch one observation to seed the first stage",
    )
    parser.add_argument(
        "--use-current-as-home",
        action="store_true",
        help="when --use-observed-initial is set, use the observed end-effector pose as this run's home pose",
    )
    parser.add_argument(
        "--stage-timeout-margin",
        type=float,
        default=10.0,
        help="extra seconds allowed for observation snapshots during stage execution",
    )
    parser.add_argument("--no-decode-h264", dest="decode_images", action="store_false")
    parser.add_argument("--report-latency", action="store_true")
    parser.add_argument("--latency-report-period", type=float, default=2.0)
    parser.add_argument(
        "--record-trajectory-jsonl",
        type=Path,
        default=None,
        help="write per-tick commanded pose/gripper and observed pose/joints for offline IK continuity analysis",
    )

    parser.add_argument(
        "--arm-channel",
        default="endpose",
        help="policy cmd arm/cartesian action channel that publishes end_effector_pose",
    )
    parser.add_argument(
        "--gripper-channel",
        default="auto",
        help="policy cmd gripper action channel publishing parallel_position; auto matches any parallel_position target",
    )
    parser.add_argument(
        "--handle-pos",
        nargs=3,
        type=float,
        required=True,
        metavar=("X", "Y", "Z"),
        help="fixed handle grasp point in robot-base frame; GT-calculation placeholder for now",
    )
    parser.add_argument(
        "--home-pose",
        nargs=7,
        type=float,
        default=list(DEFAULT_HOME_EE_POSE),
        metavar=("X", "Y", "Z", "QX", "QY", "QZ", "QW"),
        help="fallback/home end-effector pose for cartesian retreat",
    )
    parser.add_argument(
        "--home-joints",
        nargs=6,
        type=float,
        default=list(DEFAULT_HOME_JOINTS),
        metavar="RAD",
        help="initial/home joint target; used when manifest exposes joint_position",
    )
    parser.add_argument(
        "--grasp-quat",
        nargs=4,
        type=float,
        default=None,
        metavar=("QX", "QY", "QZ", "QW"),
        help="base grasp orientation before horizontal-handle alignment; defaults to this run's home pose quaternion",
    )
    parser.add_argument(
        "--pre-grasp-dist", type=float, default=0.10, help="pre-grasp offset along negative tool x"
    )
    parser.add_argument("--gripper-align-axis", choices=("x", "y", "z"), default="x")
    parser.add_argument("--gripper-align-deg", type=float, default=90.0)
    parser.add_argument("--gripper-align-frame", choices=("local", "world"), default="world")
    parser.add_argument("--handle-rotate-axis", choices=("x", "y", "z"), default="x")
    parser.add_argument("--handle-rotate-deg", type=float, default=90.0)
    parser.add_argument("--handle-rotate-frame", choices=("local", "world"), default="world")

    parser.add_argument("--gripper-open", type=float, default=0.080)
    parser.add_argument("--gripper-closed", type=float, default=0.005)

    parser.add_argument("--open-gripper-duration", type=float, default=0.5)
    parser.add_argument("--home-duration", type=float, default=2.0)
    parser.add_argument("--pre-grasp-duration", type=float, default=1.5)
    parser.add_argument("--grasp-duration", type=float, default=0.5)
    parser.add_argument("--close-gripper-duration", type=float, default=0.5)
    parser.add_argument("--rotate-duration", type=float, default=0.5)
    parser.add_argument(
        "--open-duration",
        type=float,
        default=2.0,
        help="fallback opening duration when no --open-trajectory",
    )
    parser.add_argument(
        "--return-duration",
        type=float,
        default=1.5,
        help="fallback return duration when no --return-trajectory",
    )
    parser.add_argument("--release-gripper-duration", type=float, default=0.8)
    parser.add_argument("--retreat-duration", type=float, default=2.0)
    parser.add_argument(
        "--assist-placeholder-duration",
        type=float,
        default=0.2,
        help="hold duration for the future door-state/6-DOF assist hook",
    )
    parser.add_argument(
        "--enable-sixdof-assist",
        action="store_true",
        help="after open_trajectory, check door angle and move sixdof platform if needed",
    )
    parser.add_argument("--door-target-angle-deg", type=float, default=40.0)
    parser.add_argument("--sixdof-step-mm", type=float, default=20.0)
    parser.add_argument("--sixdof-step-ms", type=int, default=100)
    parser.add_argument("--sixdof-max-forward-mm", type=float, default=200.0)
    parser.add_argument("--sixdof-assist-timeout-s", type=float, default=3.0)
    parser.add_argument("--sixdof-max-yaw-deg", type=float, default=-6.0)
    parser.add_argument(
        "--sixdof-return-time-ms",
        type=int,
        default=0,
        help="time for one-shot sixdof return during retreat_home; <=0 derives from travel/step",
    )

    parser.add_argument(
        "--open-trajectory", default=None, help="JSON trajectory played after handle rotation"
    )
    parser.add_argument(
        "--return-trajectory",
        default=None,
        help="JSON trajectory returning from opened door to handle",
    )
    parser.add_argument("--open-start-frame", type=int, default=0)
    parser.add_argument("--open-end-frame", type=int, default=None)
    parser.add_argument("--return-start-frame", type=int, default=0)
    parser.add_argument("--return-end-frame", type=int, default=None)
    parser.add_argument(
        "--trajectory-rate-hz", type=float, default=None, help="override JSON trajectory rate"
    )
    parser.add_argument(
        "--trajectory-speed-scale", type=float, default=1.0, help=">1 slower, <1 faster"
    )
    parser.add_argument(
        "--open-delta",
        nargs=3,
        type=float,
        default=[0.10, 0.0, 0.0],
        metavar=("DX", "DY", "DZ"),
        help="fallback opening displacement when no --open-trajectory is provided",
    )

    parser.add_argument("--start-at", choices=STAGE_ORDER, default=None)
    parser.add_argument("--stop-after", choices=STAGE_ORDER, default=None)
    parser.add_argument("--only-stage", choices=STAGE_ORDER, default=None)
    parser.add_argument("--prompt-between-stages", action="store_true")
    parser.add_argument(
        "--wait-reached",
        action="store_true",
        help="after each stage, keep publishing the final target until observed arm state reaches it",
    )
    parser.add_argument("--wait-reached-timeout-s", type=float, default=5.0)
    parser.add_argument("--wait-reached-settle-s", type=float, default=0.3)
    parser.add_argument("--joint-tolerance-rad", type=float, default=0.03)
    parser.add_argument("--pose-position-tolerance-m", type=float, default=0.015)
    parser.add_argument("--pose-orientation-tolerance-deg", type=float, default=8.0)
    parser.add_argument(
        "--skip-reached-stage",
        action="append",
        choices=(*STAGE_ORDER, "return_home_on_exit"),
        default=[],
        help="stage name to exclude from --wait-reached; repeat for multiple stages",
    )
    parser.add_argument(
        "--hold-final-s",
        type=float,
        default=0.0,
        help="after selected stages, keep publishing the final target for this many seconds",
    )
    parser.add_argument(
        "--return-home-on-exit",
        action="store_true",
        help="after selected/debug stages, execute a retreat-home stage before stopping",
    )
    parser.add_argument(
        "--dry-run", action="store_true", help="print planned stages without connecting"
    )
    parser.set_defaults(decode_images=True)
    return parser


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = build_parser()
    apply_task_config_defaults(parser, argv, script_path=Path(__file__))
    return parser.parse_args(argv)


def main() -> None:
    args = parse_args()
    if args.action_hz <= 0.0:
        raise SystemExit("--action-hz must be positive")
    asyncio.run(run(args))


if __name__ == "__main__":
    main()
