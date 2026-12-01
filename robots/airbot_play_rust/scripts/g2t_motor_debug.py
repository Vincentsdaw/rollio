"""Diagnose the G2T parallel-width clamp by correlating the *raw* OD motor
angle on can0 with the width the device publishes.

Why this exists
---------------
When the G2T output axis is back-driven by hand, the reported parallel width
climbs from ~-0.05 mm up to ~11 mm and then snaps back to -0.05 mm. The width
is derived from the OD motor angle via a clamped polynomial
(`grip_pos_to_mm` in `third_party/airbot-play-rust/src/eef/g2t.rs`). This
script taps the same data the device sees so we can tell *which* of these is
happening at the snap-back point:

  * encoder/firmware discontinuity  -> raw `pos_int` jumps non-monotonically
    (e.g. wraps near 0x0000/0xFFFF, or +12.5 rad -> -12.5 rad), or
  * mechanical return to closed     -> raw `pos_int` slides smoothly back
    through motor angle 0 rad and the closed clamp kicks in.

It reads CAN id 7 (the G2T OD motor, `DEFAULT_EEF_MOTOR_ID`) straight off the
SocketCAN bus with the stdlib only, decodes the OD *feedback* frame exactly
like `OdProtocol::inspect`, and recomputes width with the exact polynomial.
SocketCAN delivers a copy of every frame to every bound raw socket, so this
runs happily alongside the live `rollio-device-airbot-play` process.

If `iceoryx2` is importable (run via `uv run`), it also:
  * sets the g2t channel to free-drive so the axis is back-drivable, and
  * subscribes to the published `parallel_position` to confirm the device's
    width matches the width recomputed here.

Views
-----
  * dashboard (default on a TTY): a live status panel that refreshes in place
    so you can watch motor angle / width while rotating, with min/max seen and
    the most recent JUMP.
  * trace (default when piped/redirected): one row per width change, JUMP rows
    flagged. Every JUMP is always appended to --log regardless of view.

Usage
-----
    # full live dashboard (sets free-drive + cross-checks published width):
    uv run python robots/airbot_play_rust/scripts/g2t_motor_debug.py \
        --bus-root airbot_play

    # CAN-only, observe only, do not touch mode:
    python3 robots/airbot_play_rust/scripts/g2t_motor_debug.py --no-iox \
        --no-free-drive

Then slowly rotate the G2T output axis by hand and watch the panel. Ctrl-C to
stop. Snap-back events are saved to /tmp/g2t_debug.log by default.
"""

from __future__ import annotations

import argparse
import ctypes
import math
import socket
import struct
import sys
import time
from typing import Any, ClassVar

# --- G2T kinematics (mirror of src/eef/g2t.rs) ---------------------------------

CAN_ID = 7  # DEFAULT_EEF_MOTOR_ID
POS_MIN = -12.5  # OdProtocol POS_MIN (rad)
POS_MAX = 12.5  # OdProtocol POS_MAX (rad)
GRIP_N_MAX = 2.00404205


def grip_poly_eval(n: float) -> float:
    r = 0.21401892
    r = r * n - 0.49277601
    r = r * n + 3.92532413
    r = r * n - 16.90450749
    r = r * n - 30.17468821
    r = r * n + 97.75153295
    return r


def grip_pos_to_mm(pos_rad: float) -> tuple[float, str, float]:
    """Return (width_mm, clamp_end, raw_n) for a motor angle in rad.

    clamp_end is "" (no clamp), "closed", or "open".
    """
    motor_n = pos_rad / (2.0 * math.pi)
    raw_n = GRIP_N_MAX - motor_n
    raw_n_c = max(0.0, min(GRIP_N_MAX, raw_n))
    end = ""
    if raw_n_c != raw_n:
        end = "closed" if raw_n > GRIP_N_MAX else "open"
    return grip_poly_eval(raw_n_c), end, raw_n


def pos_int_to_rad(pos_int: int) -> float:
    # inverse_range_map_f32(pos_int, 0, 0xFFFF, POS_MIN, POS_MAX)
    return POS_MIN + (pos_int / 65535.0) * (POS_MAX - POS_MIN)


# --- raw SocketCAN reader ------------------------------------------------------

# struct can_frame { u32 can_id; u8 len; u8 pad; u8 res0; u8 len8_dlc; u8 data[8]; }
CAN_FRAME_FMT = "=IB3x8s"
CAN_FRAME_SIZE = struct.calcsize(CAN_FRAME_FMT)


def open_can(iface: str) -> socket.socket:
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((iface,))
    can_filter = struct.pack("=II", CAN_ID, socket.CAN_SFF_MASK)
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, can_filter)
    sock.setblocking(False)
    return sock


def decode_feedback(dlc: int, data: bytes) -> int | None:
    """Return raw pos_int if this is an OD motion *feedback* frame, else None.

    OD feedback frames are dlc 7 with mode bits 0x20; the device's outbound PV
    command shares the 0x20 mode but is dlc 8 (`OdProtocol::inspect`).
    """
    if dlc != 7:
        return None
    if (data[0] & 0xE0) != 0x20:
        return None
    return (data[1] << 8) | data[2]


# --- optional iceoryx2 plumbing (mirror of airbot_g2t_keyboard.py) -------------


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


def mode_label(value: int | None) -> str:
    return {
        0: "disabled",
        1: "enabled",
        2: "free-drive",
        3: "command-following",
        4: "identifying",
        None: "unknown",
    }.get(value, f"unknown({value})")


class IoxView:
    """Holds the iceoryx2 node + g2t mode/position endpoints, or is inert."""

    def __init__(self, bus_root: str, channel: str) -> None:
        self.ok = False
        self.measured_m: float | None = None
        self.reported_mode: int | None = None
        try:
            import iceoryx2
        except Exception as exc:  # pragma: no cover - env dependent
            self._reason = f"iceoryx2 unavailable ({exc})"
            return
        self._iox = iceoryx2
        iceoryx2.set_log_level_from_env_or(iceoryx2.LogLevel.Warn)
        self._node = iceoryx2.NodeBuilder.new().create(iceoryx2.ServiceType.Ipc)

        def svc(name: str, struct_type: Any, kind: str) -> Any:
            builder = self._node.service_builder(iceoryx2.ServiceName.new(name)).publish_subscribe(
                struct_type
            )
            handle = builder.open()
            if kind == "pub":
                return handle.publisher_builder().create()
            return handle.subscriber_builder().create()

        self._mode_pub = svc(f"{bus_root}/{channel}/control/mode", DeviceChannelMode, "pub")
        self._mode_sub = svc(f"{bus_root}/{channel}/info/mode", DeviceChannelMode, "sub")
        self._pos_sub = svc(
            f"{bus_root}/{channel}/states/parallel_position", ParallelVector2, "sub"
        )
        self.ok = True
        self._reason = "ok"

    def reason(self) -> str:
        return self._reason

    def set_free_drive(self) -> None:
        if self.ok:
            self._mode_pub.send_copy(DeviceChannelMode(DeviceChannelMode.FREE_DRIVE))

    def drain(self) -> None:
        if not self.ok:
            return
        while True:
            sample = self._mode_sub.receive()
            if sample is None:
                break
            self.reported_mode = int(sample.payload().contents.value)
        while True:
            sample = self._pos_sub.receive()
            if sample is None:
                break
            payload = sample.payload().contents
            if int(payload.len) >= 1:
                self.measured_m = float(payload.values[0])


# --- shared runtime state ------------------------------------------------------


class State:
    def __init__(self) -> None:
        self.pos_int = 0
        self.motor_rad = 0.0
        self.raw_n = 0.0
        self.mm = 0.0
        self.clamp_end = ""
        self.have_sample = False
        self.min_mm = math.inf
        self.max_mm = -math.inf
        self.samples = 0
        self.start = time.monotonic()
        self.last_jump: str | None = None

    def update(self, pos_int: int) -> None:
        self.pos_int = pos_int
        self.motor_rad = pos_int_to_rad(pos_int)
        self.mm, self.clamp_end, self.raw_n = grip_pos_to_mm(self.motor_rad)
        self.min_mm = min(self.min_mm, self.mm)
        self.max_mm = max(self.max_mm, self.mm)
        self.samples += 1
        self.have_sample = True

    def rate_hz(self) -> float:
        dt = time.monotonic() - self.start
        return self.samples / dt if dt > 0 else 0.0


# --- views ---------------------------------------------------------------------


def render_dashboard(st: State, iox: IoxView | None, iface: str) -> None:
    dev = (
        f"{iox.measured_m * 1000:8.2f} mm"
        if (iox is not None and iox.measured_m is not None)
        else "     n/a"
    )
    mode = mode_label(iox.reported_mode) if (iox is not None and iox.ok) else "(no iox)"
    clamp = st.clamp_end if st.clamp_end else "none"
    motor_rev = st.motor_rad / (2.0 * math.pi)
    lines = [
        f"G2T Motor Status   iface={iface}  can_id={CAN_ID}   mode={mode}",
        "-" * 58,
        f"  raw pos_int : 0x{st.pos_int:04X}  ({st.pos_int})",
        f"  motor angle : {st.motor_rad:9.4f} rad   ({motor_rev:7.4f} rev)",
        f"  raw_n       : {st.raw_n:9.4f}        clamp: {clamp}",
        f"  width (calc): {st.mm:9.3f} mm",
        f"  width (dev) : {dev}",
        f"  range seen  : min {st.min_mm:8.3f} mm   max {st.max_mm:8.3f} mm",
        f"  last JUMP   : {st.last_jump or '(none yet)'}",
        f"  samples     : {st.samples}   (~{st.rate_hz():.0f} Hz)",
        "-" * 58,
        "  Rotate the output axis slowly. Ctrl-C to stop.",
    ]
    sys.stdout.write("\x1b[2J\x1b[H" + "\n".join(lines) + "\n")
    sys.stdout.flush()


# --- main loop -----------------------------------------------------------------


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="G2T raw-motor vs width debug trace")
    p.add_argument("--iface", default="can0", help="SocketCAN interface (default: can0)")
    p.add_argument("--bus-root", default="airbot_play", help="Device bus_root")
    p.add_argument("--channel", default="g2t", help="EEF channel type")
    p.add_argument(
        "--view",
        choices=("auto", "dashboard", "trace"),
        default="auto",
        help="auto: dashboard on a TTY, trace when redirected",
    )
    p.add_argument("--refresh-ms", type=int, default=80, help="Dashboard refresh interval")
    p.add_argument(
        "--min-delta",
        type=float,
        default=0.1,
        help="trace: print a row when width moves at least this many mm",
    )
    p.add_argument(
        "--jump-mm",
        type=float,
        default=3.0,
        help="Flag a JUMP when consecutive samples differ by this many mm",
    )
    p.add_argument(
        "--log",
        default="/tmp/g2t_debug.log",
        help="Append JUMP events here (default /tmp/g2t_debug.log)",
    )
    p.add_argument("--no-iox", action="store_true", help="CAN-only; skip iceoryx2")
    p.add_argument(
        "--no-free-drive",
        action="store_true",
        help="Do not switch the channel to free-drive",
    )
    return p.parse_args()


def main() -> int:
    args = parse_args()
    try:
        can = open_can(args.iface)
    except OSError as exc:
        print(f"failed to open {args.iface}: {exc}", file=sys.stderr)
        return 1

    iox = IoxView(args.bus_root, args.channel) if not args.no_iox else None
    if iox is not None and not iox.ok:
        print(f"[iox] {iox.reason()} -- continuing CAN-only", file=sys.stderr)
        iox = None
    if iox is not None and not args.no_free_drive:
        iox.set_free_drive()

    use_dashboard = args.view == "dashboard" or (args.view == "auto" and sys.stdout.isatty())

    logf = open(args.log, "a", buffering=1)  # noqa: SIM115 - long-lived handle
    logf.write(f"\n# === g2t_motor_debug start {time.strftime('%Y-%m-%d %H:%M:%S')} ===\n")

    st = State()
    prev_mm: float | None = None
    prev_pos_int: int | None = None
    last_printed_mm: float | None = None
    last_render = 0.0

    if not use_dashboard:
        print(
            "Reading CAN id 7 feedback. Rotate the G2T output axis slowly.\n"
            "Columns: time | pos_int(hex) | motor_rad | raw_mm | dev_mm | note\n"
            "Ctrl-C to stop.\n"
        )
        print(f"{'time':<12} {'pos_int':>11} {'motor_rad':>10} {'raw_mm':>9} {'dev_mm':>8}  note")

    while True:
        while True:
            try:
                buf = can.recv(CAN_FRAME_SIZE)
            except BlockingIOError:
                break
            can_id, dlc, data = struct.unpack(CAN_FRAME_FMT, buf)
            can_id &= socket.CAN_SFF_MASK
            if can_id != CAN_ID:
                continue
            pos_int = decode_feedback(dlc, data)
            if pos_int is None:
                continue
            st.update(pos_int)

            is_jump = prev_mm is not None and abs(st.mm - prev_mm) >= args.jump_mm
            if is_jump:
                d = pos_int - (prev_pos_int or 0)
                ts = time.strftime("%H:%M:%S")
                jump_desc = (
                    f"{prev_mm:.2f}->{st.mm:.2f} mm  "
                    f"pos_int {prev_pos_int}->{pos_int} (d={d:+d})  @ {ts}"
                )
                st.last_jump = jump_desc
                logf.write(
                    f"{ts} JUMP {jump_desc}  "
                    f"motor_rad {pos_int_to_rad(prev_pos_int or 0):.4f}->"
                    f"{st.motor_rad:.4f}\n"
                )

            if not use_dashboard:
                should_print = (
                    is_jump
                    or last_printed_mm is None
                    or abs(st.mm - last_printed_mm) >= args.min_delta
                )
                if should_print:
                    dev_mm = (
                        f"{iox.measured_m * 1000:8.2f}"
                        if (iox is not None and iox.measured_m is not None)
                        else "     n/a"
                    )
                    note = ""
                    if is_jump:
                        note = f"JUMP {st.last_jump}"
                    if st.clamp_end:
                        note += f" [CLAMP-{st.clamp_end}]"
                    ts = time.strftime("%H:%M:%S") + f".{int((time.time() % 1) * 1000):03d}"
                    line = (
                        f"{ts:<12} 0x{pos_int:04X}={pos_int:<5d} "
                        f"{st.motor_rad:10.4f} {st.mm:9.3f} {dev_mm}  {note}"
                    )
                    print(line)
                    last_printed_mm = st.mm

            prev_mm = st.mm
            prev_pos_int = pos_int

        if iox is not None:
            iox.drain()

        if use_dashboard:
            now = time.monotonic()
            if now - last_render >= args.refresh_ms / 1000.0:
                render_dashboard(st, iox, args.iface)
                last_render = now

        time.sleep(0.002)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nstopped")
