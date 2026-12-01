"""Keyboard test for a G2T parallel gripper on a running AIRBOT Play device.

Drives the gripper between fully closed (0 mm) and 80 mm open via iceoryx2
Parallel MIT commands. Requires `rollio-device-airbot-play` already running
with a G2T config (e.g. `airbot-g2t.toml`).

In addition to the commanded/measured parallel width it reports:
  * the joint position target -- the motor angle the width target maps to via
    `grip_mm_to_pos` (the same width->motor mapping the device commands), and
  * the actual joint position -- decoded live from the OD motor's motion
    feedback frames read straight off SocketCAN (`--iface`, default can0).

Prerequisites:

  # Terminal 1 — start the device (set interface/id in the TOML first)
  rollio-device-airbot-play run --config airbot-g2t.toml

  # Terminal 2 — this script (bus_root must match the config)
  uv run python robots/airbot_play_rust/scripts/airbot_g2t_keyboard.py \\
      --bus-root airbot_play

  Install the matching iceoryx2 wheel once if needed:
  uv pip install dist/iceoryx2-*.whl

Controls:

  0            Send target 0 mm (closed)
  8            Send target 80 mm open
  9            Send target 98 mm open
  space        Toggle closed / 80 mm
  c            Set g2t channel to command-following (required for motion)
  f            Set g2t channel to free-drive (feedback only)
  q            Quit
"""

from __future__ import annotations

import argparse
import ctypes
import math
import select
import socket
import struct
import sys
import termios
import time
import tty
from dataclasses import dataclass
from typing import Any, ClassVar

import iceoryx2

CLOSED_M = 0.0
OPEN_80MM_M = 0.080
OPEN_98MM_M = 0.098
# kp/kd=0 lets the device fill motor gains from its per-EEF defaults
# (see airbot_play_rust::eef::default_mit_gains_for / g2t::DEFAULT_MIT_KP).

# --- G2T width <-> motor-angle mapping (mirror of src/eef/g2t.rs) ------------
# CAN id of the G2T OD motor (DEFAULT_EEF_MOTOR_ID in eef/runtime.rs).
G2T_MOTOR_CAN_ID = 7
# OD position field aliasing range (OdProtocol POS_MIN/POS_MAX), in radians.
OD_POS_MIN = -12.5
OD_POS_MAX = 12.5
GRIP_N_MAX = 2.00404205
GRIP_N_MOTOR_MAX = 12.5 / (2.0 * math.pi)


def grip_inv_poly_eval(grip_mm: float) -> float:
    r = -1.45155965e-10
    r = r * grip_mm + 2.92229449e-8
    r = r * grip_mm - 2.72917502e-6
    r = r * grip_mm + 1.24852183e-4
    r = r * grip_mm - 0.0206430053
    r = r * grip_mm + 2.00404205
    return r


def grip_mm_to_pos(grip_mm: float) -> float:
    """Motor angle (rad) commanded for a parallel width in mm.

    Mirrors `grip_mm_to_pos` in g2t.rs: the control path clamps the solved
    angle to [0, 12.5] rad, so an over-full-open width saturates at 12.5 rad.
    """
    raw_n = grip_inv_poly_eval(grip_mm)
    motor_n = GRIP_N_MAX - raw_n
    motor_n = max(0.0, min(GRIP_N_MOTOR_MAX, motor_n))
    return motor_n * 2.0 * math.pi


def target_m_to_joint_rad(target_m: float) -> float:
    return grip_mm_to_pos(target_m * 1000.0)


def pos_int_to_rad(pos_int: int) -> float:
    # inverse_range_map_f32(pos_int, 0, 0xFFFF, OD_POS_MIN, OD_POS_MAX)
    return OD_POS_MIN + (pos_int / 65535.0) * (OD_POS_MAX - OD_POS_MIN)


# --- raw SocketCAN feedback reader (decodes the OD motion-feedback frame) -----
# struct can_frame { u32 can_id; u8 len; u8 pad; u8 res0; u8 len8_dlc; u8 data[8]; }
_CAN_FRAME_FMT = "=IB3x8s"
_CAN_FRAME_SIZE = struct.calcsize(_CAN_FRAME_FMT)


def open_can(iface: str) -> tuple[Any, str]:
    """Open a non-blocking raw CAN socket filtered to the G2T motor id.

    Returns (socket, "") on success or (None, reason) on failure so the UI can
    keep running with the joint readout disabled.
    """
    try:
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        sock.bind((iface,))
        can_filter = struct.pack("=II", G2T_MOTOR_CAN_ID, socket.CAN_SFF_MASK)
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, can_filter)
        sock.setblocking(False)
    except OSError as exc:
        return None, str(exc)
    return sock, ""


def decode_feedback_pos_int(dlc: int, data: bytes) -> int | None:
    """Return raw pos_int for an OD motion-*feedback* frame, else None.

    Feedback frames are dlc 7 with mode bits 0x20; the device's outbound PV
    command shares the 0x20 mode but is dlc 8 (`OdProtocol::inspect`).
    """
    if dlc != 7 or (data[0] & 0xE0) != 0x20:
        return None
    return (data[1] << 8) | data[2]


class DeviceChannelMode(ctypes.c_int):
    DISABLED = 0
    ENABLED = 1
    FREE_DRIVE = 2
    COMMAND_FOLLOWING = 3
    IDENTIFYING = 4

    @staticmethod
    def type_name() -> str:
        return "DeviceChannelMode"


class ParallelVector2(ctypes.Structure):
    _fields_: ClassVar = [
        ("timestamp_us", ctypes.c_uint64),
        ("len", ctypes.c_uint32),
        ("values", ctypes.c_double * 2),
    ]

    @staticmethod
    def type_name() -> str:
        return "ParallelVector2"


class ParallelMitCommand2(ctypes.Structure):
    _fields_: ClassVar = [
        ("timestamp_us", ctypes.c_uint64),
        ("len", ctypes.c_uint32),
        ("position", ctypes.c_double * 2),
        ("velocity", ctypes.c_double * 2),
        ("effort", ctypes.c_double * 2),
        ("kp", ctypes.c_double * 2),
        ("kd", ctypes.c_double * 2),
    ]

    @staticmethod
    def type_name() -> str:
        return "ParallelMitCommand2"


def mode_label(value: int | None) -> str:
    return {
        DeviceChannelMode.DISABLED: "disabled",
        DeviceChannelMode.ENABLED: "enabled",
        DeviceChannelMode.FREE_DRIVE: "free-drive",
        DeviceChannelMode.COMMAND_FOLLOWING: "command-following",
        DeviceChannelMode.IDENTIFYING: "identifying",
        None: "unknown",
    }.get(value, f"unknown({value})")


def channel_mode_control_service(bus_root: str, channel_type: str) -> str:
    return f"{bus_root}/{channel_type}/control/mode"


def channel_mode_info_service(bus_root: str, channel_type: str) -> str:
    return f"{bus_root}/{channel_type}/info/mode"


def channel_command_service(bus_root: str, channel_type: str, command_kind: str) -> str:
    return f"{bus_root}/{channel_type}/commands/{command_kind}"


def channel_state_service(bus_root: str, channel_type: str, state_kind: str) -> str:
    return f"{bus_root}/{channel_type}/states/{state_kind}"


@dataclass
class G2tView:
    bus_root: str
    channel_type: str
    mode_publisher: Any
    mode_subscriber: Any
    mit_publisher: Any
    position_subscriber: Any
    can_sock: Any = None
    can_status: str = "not opened"
    reported_mode: int | None = None
    last_sent_mode: int | None = None
    target_m: float = CLOSED_M
    measured_m: float | None = None
    measured_at: float = 0.0
    measured_joint_rad: float | None = None
    measured_joint_at: float = 0.0
    status: str = "ready"


class RawTerminal:
    def __enter__(self) -> RawTerminal:
        if not sys.stdin.isatty():
            raise SystemExit("This script requires an interactive TTY.")
        self._fd = sys.stdin.fileno()
        self._old = termios.tcgetattr(self._fd)
        tty.setcbreak(self._fd)
        sys.stdout.write("\x1b[?25l")
        sys.stdout.flush()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)
        sys.stdout.write("\x1b[?25h\x1b[0m\n")
        sys.stdout.flush()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="G2T gripper keyboard test (0 ↔ 80 mm)")
    parser.add_argument(
        "--bus-root",
        default="airbot_play",
        help="Device bus_root from config (default: airbot_play).",
    )
    parser.add_argument(
        "--channel",
        default="g2t",
        help="Parallel gripper channel type (default: g2t).",
    )
    parser.add_argument(
        "--refresh-ms",
        type=int,
        default=100,
        help="UI poll interval in milliseconds.",
    )
    parser.add_argument(
        "--iface",
        default="can0",
        help="SocketCAN interface for the raw joint-position readout (default: can0).",
    )
    return parser.parse_args()


def open_g2t_view(iox2: Any, node: Any, bus_root: str, channel_type: str) -> G2tView:
    mode_control = (
        node.service_builder(
            iox2.ServiceName.new(channel_mode_control_service(bus_root, channel_type))
        )
        .publish_subscribe(DeviceChannelMode)
        .open()
    )
    mode_info = (
        node.service_builder(
            iox2.ServiceName.new(channel_mode_info_service(bus_root, channel_type))
        )
        .publish_subscribe(DeviceChannelMode)
        .open()
    )
    mit_cmd = (
        node.service_builder(
            iox2.ServiceName.new(channel_command_service(bus_root, channel_type, "parallel_mit"))
        )
        .publish_subscribe(ParallelMitCommand2)
        .open()
    )
    position_state = (
        node.service_builder(
            iox2.ServiceName.new(channel_state_service(bus_root, channel_type, "parallel_position"))
        )
        .publish_subscribe(ParallelVector2)
        .open()
    )
    return G2tView(
        bus_root=bus_root,
        channel_type=channel_type,
        mode_publisher=mode_control.publisher_builder().create(),
        mode_subscriber=mode_info.subscriber_builder().create(),
        mit_publisher=mit_cmd.publisher_builder().create(),
        position_subscriber=position_state.subscriber_builder().create(),
    )


def read_key() -> str | None:
    ready, _, _ = select.select([sys.stdin], [], [], 0.0)
    if not ready:
        return None
    return sys.stdin.read(1)


def send_mode(view: G2tView, mode_value: int) -> None:
    view.mode_publisher.send_copy(DeviceChannelMode(mode_value))
    view.last_sent_mode = mode_value
    view.status = f"mode → {mode_label(mode_value)}"


def send_target(view: G2tView, position_m: float) -> None:
    cmd = ParallelMitCommand2()
    cmd.timestamp_us = int(time.time() * 1_000_000)
    cmd.len = 1
    cmd.position[0] = position_m
    cmd.velocity[0] = 0.0
    cmd.effort[0] = 0.0
    cmd.kp[0] = 0.0
    cmd.kd[0] = 0.0
    view.mit_publisher.send_copy(cmd)
    view.target_m = position_m
    view.status = f"target → {position_m * 1000:.1f} mm"


def drain_mode(view: G2tView) -> None:
    while True:
        sample = view.mode_subscriber.receive()
        if sample is None:
            return
        view.reported_mode = int(sample.payload().contents.value)


def drain_position(view: G2tView) -> None:
    while True:
        sample = view.position_subscriber.receive()
        if sample is None:
            return
        payload = sample.payload().contents
        if int(payload.len) >= 1:
            view.measured_m = float(payload.values[0])
            view.measured_at = time.monotonic()


def drain_can(view: G2tView) -> None:
    if view.can_sock is None:
        return
    while True:
        try:
            buf = view.can_sock.recv(_CAN_FRAME_SIZE)
        except BlockingIOError:
            return
        except OSError as exc:
            view.can_status = f"recv error: {exc}"
            view.can_sock = None
            return
        can_id, dlc, data = struct.unpack(_CAN_FRAME_FMT, buf)
        if (can_id & socket.CAN_SFF_MASK) != G2T_MOTOR_CAN_ID:
            continue
        pos_int = decode_feedback_pos_int(dlc, data)
        if pos_int is None:
            continue
        view.measured_joint_rad = pos_int_to_rad(pos_int)
        view.measured_joint_at = time.monotonic()


def render(view: G2tView) -> None:
    sys.stdout.write("\x1b[2J\x1b[H")
    print("G2T Gripper Keyboard Test (0 ↔ 80 mm)")
    print(f"bus_root: {view.bus_root}   channel: {view.channel_type}")
    print()
    print(f"mode:          {mode_label(view.reported_mode)}")
    target_joint = target_m_to_joint_rad(view.target_m)
    print(f"target:        {view.target_m * 1000:.2f} mm")
    print(f"  joint target:{target_joint:8.4f} rad   (width -> motor mapping)")
    if view.measured_m is None:
        print("measured:      (no feedback yet)")
    else:
        age = time.monotonic() - view.measured_at
        print(f"measured:      {view.measured_m * 1000:.2f} mm  ({age:.2f}s ago)")
    if view.measured_joint_rad is None:
        detail = "(no CAN frames yet)" if view.can_sock is not None else f"({view.can_status})"
        print(f"  joint actual:{'':>4}{detail}   (from CAN id {G2T_MOTOR_CAN_ID})")
    else:
        age = time.monotonic() - view.measured_joint_at
        print(
            f"  joint actual:{view.measured_joint_rad:8.4f} rad   "
            f"(from CAN id {G2T_MOTOR_CAN_ID}, {age:.2f}s ago)"
        )
    print(f"status:        {view.status}")
    print()
    print("keys: 0=closed  8=80mm  9=98mm  space=toggle  c=command-following  f=free-drive  q=quit")
    sys.stdout.flush()


def main() -> int:
    args = parse_args()
    iceoryx2.set_log_level_from_env_or(iceoryx2.LogLevel.Warn)
    node = iceoryx2.NodeBuilder.new().create(iceoryx2.ServiceType.Ipc)
    view = open_g2t_view(iceoryx2, node, args.bus_root, args.channel)
    refresh = iceoryx2.Duration.from_millis(max(args.refresh_ms, 10))

    view.can_sock, can_err = open_can(args.iface)
    view.can_status = f"{args.iface}: {can_err}" if can_err else f"{args.iface} ok"

    send_mode(view, DeviceChannelMode.FREE_DRIVE)

    with RawTerminal():
        while True:
            key = read_key()
            if key == "q":
                return 0
            if key == "0":
                send_target(view, CLOSED_M)
            elif key == "8":
                send_target(view, OPEN_80MM_M)
            elif key == "9":
                send_target(view, OPEN_98MM_M)
            elif key == " ":
                next_target = OPEN_80MM_M if abs(view.target_m - CLOSED_M) < 1e-6 else CLOSED_M
                send_target(view, next_target)
            elif key == "c":
                send_mode(view, DeviceChannelMode.COMMAND_FOLLOWING)
            elif key == "f":
                send_mode(view, DeviceChannelMode.FREE_DRIVE)

            drain_mode(view)
            drain_position(view)
            drain_can(view)
            render(view)

            try:
                node.wait(refresh)
            except iceoryx2.NodeWaitFailure:
                return 0


if __name__ == "__main__":
    raise SystemExit(main())
