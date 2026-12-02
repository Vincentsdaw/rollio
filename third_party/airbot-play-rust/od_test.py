"""The Python3 API for the OD motor parser"""
from __future__ import annotations

import math
import struct
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Callable

import can
from arm_control_py.basic_part import _map_range, _unmap_range, ControlMode


@dataclass
class OdError:
    """The error code structure"""

    code: int
    name: str


OD_ERRORS = [
    OdError(0x00, "NO_ERROR"),
    OdError(0x01, "OVER_VOLTAGE"),
    OdError(0x02, "UNDER_VOLTAGE"),
    OdError(0x03, "DRV"),
    OdError(0x04, "IQ_OVER_CURRENT"),
    OdError(0x05, "ABS_OVER_CURRENT"),
    OdError(0x06, "OVER_TEMP_FET"),
    OdError(0x07, "OVER_TEMP_MOTOR"),
    OdError(0x08, "GATE_DRIVER_OVER_VOLTAGE"),
    OdError(0x09, "GATE_DRIVER_UNDER_VOLTAGE"),
    OdError(0x0A, "MCU_UNDER_VOLTAGE"),
    OdError(0x0B, "BOOTING_FROM_WATCHDOG_RESET"),
    OdError(0x0C, "ENCODER_SPI"),
    OdError(0x0D, "ENCODER_SINCOS_BELOW_MIN_AMPLITUDE"),
    OdError(0x0E, "ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE"),
    OdError(0x0F, "FLASH_CORRUPTION"),
    OdError(0x10, "HIGH_OFFSET_CURRENT_SENSOR_1"),
    OdError(0x11, "HIGH_OFFSET_CURRENT_SENSOR_2"),
    OdError(0x12, "HIGH_OFFSET_CURRENT_SENSOR_3"),
    OdError(0x13, "UNBALANCED_CURRENTS"),
    OdError(0x14, "BRK"),
    OdError(0x15, "RESOLVER_LOT"),
    OdError(0x16, "RESOLVER_DOS"),
    OdError(0x17, "RESOLVER_LOS"),
]


@dataclass
class OdParam:
    """The parameter structure"""

    id: int
    implemented: bool
    name: str
    permission: str
    datatype: str
    description: str
    default: Any
    from_raw: Callable = lambda x: x
    to_raw: Callable = lambda x: x


# pylint: disable=line-too-long
# fmt: off
PARAMS = [
    #         id, implemented,                   name, permission,    datatype,                           default,                           description
    OdParam(0x00,        True,             "board_id",       "rw", "uint32-le",                        0xFFFFFFFF,                                    ""),
    OdParam(0x01,        True,           "hw_version",       "ro",   "uint8x4",                            "    ",                                    ""),
    OdParam(0x02,        True,           "fw_version",       "ro",   "uint8x4",                            "    ",                                    ""),
    OdParam(0x03,        True,             "board_sn",       "rw",     "4xstr", "".join([" " for _ in range(16)]),                   "4 response frames"),
    OdParam(0x04,        True,           "product_sn",       "rw",     "4xstr", "".join([" " for _ in range(16)]),                   "4 response frames"),
    OdParam(0x07,        True,           "board_name",       "ro",     "5xstr", "".join([" " for _ in range(16)]),                   "5 response frames"),
    OdParam(0x08,        True,        "motor_head_sn",       "rw",     "4xstr", "".join([" " for _ in range(16)]),                   "4 response frames"),
    OdParam(0x09,        True,        "motor_body_sn",       "rw",     "4xstr", "".join([" " for _ in range(16)]),                   "4 response frames"),
    OdParam(0x14,        True,    "manufacture_flags",       "rw", "uint32-be",                        0xFFFFFFFF,             "32 bits, endian unknown"),
    OdParam(0x15,        True,               "pos_kp",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x16,        True,               "pos_ki",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x17,        True,               "pos_kd",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x18,        True,        "pos_kd_filter",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x19,        True,               "vel_kp",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x1A,        True,               "vel_ki",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x1B,        True,               "vel_kd",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x1C,        True,        "vel_kd_filter",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x1D,        True,          "encoder_raw",       "ro",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x1E,        True,           "position_1",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x25,        True,         "pos_kp_store",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x26,        True,         "pos_ki_store",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x27,        True,         "pos_kd_store",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x28,        True,  "pos_kd_filter_store",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x29,        True,         "vel_kp_store",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x2A,        True,         "vel_ki_store",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x2B,        True,         "vel_kd_store",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x2C,        True,  "vel_kd_filter_store",       "rw",  "float-le",                      float('nan'),                                    ""),
    OdParam(0x2D,        True,      "encoder_initial",       "rw",  "float-le",                      float('nan'),    "encoder value at position limits"),
    OdParam(0x2E,       False,         "lock_current",       "ro", "ushort-le",                            0xFFFF,                                    ""),
    OdParam(0x2F,       False,          "AS5047_ag1c",       "ro", "ushort-le",                            0xFFFF,                                    ""),
    #         id, implemented,                  name, permission,    datatype,                            default,                           description,           from_raw,                   to_raw,
    OdParam(0x30,       False,       "foc_current_kp",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x31,       False,       "foc_current_ki",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x32,       False,        "l_current_max",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x33,       False,        "l_current_min",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x34,       False,     "l_in_current_max",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x35,       False,     "l_in_current_min",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x36,       False,    "l_abs_current_max",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x37,       False,           "l_min_erpm",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x * 1000, lambda x: int(x / 1000)),
    OdParam(0x38,       False,           "l_max_erpm",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x * 1000, lambda x: int(x / 1000)),
    OdParam(0x39,       False,            "l_min_vin",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x3A,       False,            "l_max_vin",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x3B,       False,  "l_battery_cut_start",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x3C,       False,    "l_battery_cut_end",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x3D,       False,     "l_temp_fet_start",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x3E,       False,       "l_temp_fet_end",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x3F,       False,   "l_temp_motor_start",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x40,       False,     "l_temp_motor_end",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x41,       False,     "l_temp_accel_dec",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x42,       False,           "l_watt_max",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x43,       False,           "l_watt_min",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x44,       False,             "foc_f_sw",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x * 1000, lambda x: int(x / 1000)),
    OdParam(0x45,       False, "foc_encoder_inverted",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x46,       False,   "foc_encoder_offset",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x47,       False,    "foc_encoder_ratio",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x48,       False,           "foc_pll_kp",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0x49,       False,           "foc_pll_ki",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x * 1000, lambda x: int(x / 1000)),
    OdParam(0x4A,       False,          "foc_motor_l",       "rw",  "short-le",                            0x7FFF,                                    "",  lambda x: x / 1e6,  lambda x: int(x * 1e6)),
    OdParam(0x4B,       False,          "foc_motor_r",       "rw",  "short-le",                            0x7FFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    # VESC-style parameters, > 0x80, all read-only
    OdParam(0xE1,        True,            "position",       "ro",   "float-be",                      float('nan'),                                    ""),
    OdParam(0xE2,        True,            "velocity",       "ro",   "float-be",                      float('nan'),                                    ""),
    OdParam(0xE3,        True,              "torque",       "ro",   "float-be",                      float('nan'),                                    ""),
    OdParam(0xE4,        True,               "power",       "ro",   "float-be",                      float('nan'),                                    ""),
    OdParam(0xE5,       False,        "acceleration",       "ro",   "float-be",                      float('nan'),                                    ""), # This is not correctly implemented. A 2-byte float is not possible
    OdParam(0xEB,        True,       "torque_factor",       "ro",  "ushort-be",                            0xFFFF,                                    "", lambda x: x / 1000, lambda x: int(x * 1000)),
    OdParam(0xED,        True,          "gear_ratio",       "ro",   "float-be",                      float('nan'),                                    ""),
    OdParam(0xEE,        True,         "angle_ratio",       "ro",   "float-be",                      float('nan'),                                    ""),
    OdParam(0xF0,        True,          "pole_pairs",       "ro",      "uint8",                              0xFF,                                    ""),
    OdParam(0xF1,        True,          "resistance",       "ro",   "float-be",                      float('nan'),                                    ""),
    OdParam(0xF2,        True,          "inductance",       "ro",   "float-be",                      float('nan'),                                    ""),
    OdParam(0xF3,        True,             "timeout",       "ro",  "uint32-be",                        0xFFFFFFFF,                                    ""),
]
# fmt: on
# pylint: enable=line-too-long


@dataclass
class OdMotorState:
    """The data structure for OD motor state"""

    position: float | None = None
    velocity: float | None = None
    torque: float | None = None
    temp_mos: float | None = None
    temp_rotor: float | None = None
    error: OdError = field(default_factory=lambda: OdError(0x00, "NO_ERROR"))

    params: dict[str, Any] = field(
        default_factory=lambda: {i.name: None for i in PARAMS if i.implemented}
    )

    lock_state: bool = True

    def __repr__(self) -> str:
        return f"""position: {self.position}
velocity: {self.velocity}
torque: {self.torque}
temp_mos: {self.temp_mos}
temp_rotor: {self.temp_rotor}
error: {self.error}

""" + "\n".join(
            [f"{i.name:20}: {self.params[i.name]}" for i in PARAMS if i.implemented]
        )

    @staticmethod
    def to_id(name: str) -> int | None:
        """
        find the parameter id from the name

        Args:
            name (str): the name of the parameter

        Returns:
            int | None: the id of the parameter, or None if not found
        """
        return {i.name: i.id for i in PARAMS if i.implemented}.get(name, None)

    @staticmethod
    def from_id(rid: int) -> str | None:
        """ "
        find the parameter name from the id

        Args:
            rid (int): the id of the parameter

        Returns:
            str | None: the name of the parameter, or None if not found
        """
        return {i.id: i.name for i in PARAMS if i.implemented}.get(rid, None)

    @staticmethod
    def from_raw(data: bytes, key: str) -> Any:
        """
        convert the raw data to the parameter value

        Args:
            data (bytes): the raw data from the motor
            key (str): the name of the parameter

        Returns:
            Any: the parameter value
        """
        lut = {i.name: i for i in PARAMS if i.implemented}
        if lut[key].datatype == "float-le":
            return lut[key].from_raw(struct.unpack("<f", data)[0])
        if lut[key].datatype == "float-be":
            return lut[key].from_raw(struct.unpack(">f", data)[0])
        if lut[key].datatype == "uint32-le":
            return lut[key].from_raw(struct.unpack("<I", data)[0])
        if lut[key].datatype == "uint32-be":
            return lut[key].from_raw(struct.unpack(">I", data)[0])
        if lut[key].datatype == "short-le":
            return lut[key].from_raw(struct.unpack("<h", data)[0])
        if lut[key].datatype == "uint8":
            return lut[key].from_raw(data[0])
        if lut[key].datatype == "ushort-le":
            return lut[key].from_raw(struct.unpack("<H", data)[0])
        if lut[key].datatype == "ushort-be":
            return lut[key].from_raw(struct.unpack(">H", data)[0])
        if lut[key].datatype == "uint8x4":
            return "".join([str(i) for i in data])
        if lut[key].datatype in ["4xstr", "5xstr"]:
            try:
                return data.decode()
            except UnicodeDecodeError:
                return None
        return None

    @staticmethod
    def to_raw(data: Any, key: str) -> list[bytes]:
        """
        convert the parameter value to the raw data

        Args:
            data (Any): the parameter value
            key (str): the name of the parameter

        Returns:
            list[bytes]: the raw data to send to the motor
        """
        lut = {i.name: i for i in PARAMS if i.implemented}
        if lut[key].datatype == "float-le":
            return [struct.pack("<f", lut[key].to_raw(data))]
        if lut[key].datatype == "float-be":
            return [struct.pack(">f", lut[key].to_raw(data))]
        if lut[key].datatype == "uint32-le":
            return [struct.pack("<I", lut[key].to_raw(data))]
        if lut[key].datatype == "uint32-be":
            return [struct.pack(">I", lut[key].to_raw(data))]
        if lut[key].datatype == "short-le":
            return [struct.pack("<h", lut[key].to_raw(data))]
        if lut[key].datatype == "uint8":
            return [struct.pack("<B", lut[key].to_raw(data))]
        if lut[key].datatype == "ushort-le":
            return [struct.pack("<H", lut[key].to_raw(data))]
        if lut[key].datatype == "ushort-be":
            return [struct.pack(">H", lut[key].to_raw(data))]
        if lut[key].datatype == "uint8x4":
            return [bytes(int(i) for i in lut[key].to_raw(data))]
        if lut[key].datatype in ["4xstr", "5xstr"]:
            try:
                data = bytes(lut[key].to_raw(data), encoding="ascii")
                return [data[i : i + 4] for i in range(0, len(data), 4)]
            except UnicodeEncodeError:
                return None
        return None


@dataclass
class OdMotorJointState:
    """The data structure for OD motor joint state"""

    position: float | None = None
    velocity: float | None = None
    torque: float | None = None
    temperature: float | None = None
    error: OdError = field(default_factory=lambda: OdError(0x00, "NO_ERROR"))

    def __repr__(self) -> str:
        return f"""position: {self.position}, velocity: {self.velocity}, torque: {self.torque}, temperature: {self.temperature}, error: {self.error}"""


@dataclass
class OdMotorCmd:
    """The data structure for OD motor command"""

    mode: ControlMode = ControlMode.INVALID
    position: float | None = None
    velocity: float | None = None
    current_thres: float | None = None
    kp_pos: float | None = None
    kd_pos: float | None = None
    tff: float | None = None

    def __repr__(self) -> str:
        if self.mode == ControlMode.INVALID:
            return "An invalid command"
        if self.mode == ControlMode.MIT:
            return f"MIT control: position {self.position}, velocity {self.velocity}, kp_pos {self.kp_pos}, kd_pos {self.kd_pos}, tff {self.tff}"
        if self.mode == ControlMode.POSITION:
            return f"Position control: position {self.position}, velocity {self.velocity}, current threshold {self.current_thres}"
        if self.mode == ControlMode.VELOCITY:
            return f"Velocity control: velocity {self.velocity}, current threshold {self.current_thres}"
        return "An error command should never be created"


class OdMotorParser:
    """The parser for OD motor"""

    def __init__(self, can_id: int):
        self.can_id = can_id
        self.state = OdMotorState()

    def __repr__(self) -> str:
        return f"DM motor at 0x{self.can_id:03x}\n\n" + self.state.__repr__()

    def init_params(self, bus, wait=0.01):
        """Initialize the parameters of the motor"""
        for key in self.state.params.keys():
            bus.send(self.get_param(key))
            time.sleep(wait)

    def unlock(self) -> can.Message:
        return can.Message(
            arbitration_id=0x7FF,
            data=struct.pack(">H", self.can_id) + b"\x00\x07",
            is_extended_id=False,
        )

    def lock(self) -> can.Message:
        return can.Message(
            arbitration_id=0x7FF,
            data=struct.pack(">H", self.can_id) + b"\x00\x08",
            is_extended_id=False,
        )

    # def set_zero(self) -> can.Message:
    #     raise NotImplementedError

    # def reset_error(self) -> can.Message:
    #     raise NotImplementedError

    def get_param(self, name: str) -> can.Message | None:
        """Get the parameter value from the motor"""
        param_id = OdMotorState.to_id(name)

        if param_id is None:
            return None

        if param_id <= 0x80:
            return can.Message(
                arbitration_id=self.can_id,
                data=param_id.to_bytes(length=1, byteorder="big"),
                is_extended_id=False,
            )
        # VESC-style parameters
        return can.Message(
            arbitration_id=self.can_id,
            data=b"\xE0" + (param_id - 0xE0).to_bytes(length=1, byteorder="big"),
            is_extended_id=False,
        )

    def set_param(self, name: str, value: Any) -> list[can.Message] | None:
        """Set the parameter value to the motor"""
        param_id = OdMotorState.to_id(name)

        if param_id is None:
            return None

        if param_id <= 0x80:
            data = OdMotorState.to_raw(value, name)
            return [
                can.Message(
                    arbitration_id=self.can_id | 0x080,
                    data=param_id.to_bytes(length=1, byteorder="big")
                    + (idx + 1).to_bytes(length=1, byteorder="big")
                    + i,
                    is_extended_id=False,
                )
                for idx, i in enumerate(data)
            ]

        return None  # VESC-style parameters are read-only

    def pos_ctrl(
        self, position: float, velocity: float, current_thres: float = 409.5
    ) -> can.Message | None:
        """
        Position control command for the motor

        Args:
            position (float): target position in radians
            velocity (float): max velocity in radians per second
            current_thres (float): current threshold

        Returns:
            can.Message | None: CAN message to send to the motor
        """

        pos_bytes = struct.pack(">f", position * 180.0 / math.pi)

        vel_int = int(velocity * 60.0 / 2.0 / math.pi * 10)
        if vel_int & 0x7FFF != vel_int:
            return None
        vel_bytes = struct.pack(">H", vel_int)

        cur_int = int(current_thres * 10)
        if cur_int & 0x0FFF != cur_int:
            return None
        cur_bytes = struct.pack(">H", cur_int)

        byte_out = b""
        byte_out += ((0x01 << 5) | (pos_bytes[0] >> 3)).to_bytes(
            length=1, byteorder="big"
        )  # 0, 0x01 for CSP
        byte_out += (((pos_bytes[0] & 0x07) << 5) | (pos_bytes[1] >> 3)).to_bytes(
            length=1, byteorder="big"
        )
        byte_out += (((pos_bytes[1] & 0x07) << 5) | (pos_bytes[2] >> 3)).to_bytes(
            length=1, byteorder="big"
        )
        byte_out += (((pos_bytes[2] & 0x07) << 5) | (pos_bytes[3] >> 3)).to_bytes(
            length=1, byteorder="big"
        )
        byte_out += (((pos_bytes[3] & 0x07) << 5) | (vel_bytes[0] >> 2)).to_bytes(
            length=1, byteorder="big"
        )
        byte_out += (((vel_bytes[0] & 0x03) << 6) | (vel_bytes[1] >> 2)).to_bytes(
            length=1, byteorder="big"
        )
        byte_out += (
            ((vel_bytes[1] & 0x03) << 6)
            | ((cur_bytes[0] & 0x0F) << 4)
            | (cur_bytes[1] >> 6)
        ).to_bytes(length=1, byteorder="big")
        byte_out += (((cur_bytes[1] & 0x3F) << 2) | 0x01).to_bytes(
            length=1, byteorder="big"
        )  # always ack

        return can.Message(
            arbitration_id=self.can_id,
            data=byte_out,
            is_extended_id=False,
        )

    def vel_ctrl(self, velocity: float, cur_thres: float = 409.5) -> can.Message | None:
        """
        Velocity control command for the motor

        Args:
            velocity (float): target velocity in radians per second
            cur_thres (float): current threshold
        Returns:
            can.Message | None: CAN message to send to the motor
        """

        byte_out = b""
        byte_out += ((0x02 << 5) | 0x01).to_bytes(
            length=1, byteorder="big"
        )  # 0, 0x02 for CSV, 0x01 for always ack
        byte_out += struct.pack(">f", velocity * 60.0 / 2.0 / math.pi)  # 1-4

        cur_int = int(cur_thres * 10)
        if cur_int & 0x0FFF != cur_int:
            return None
        byte_out += struct.pack(">H", cur_int)  # 5-6

        return can.Message(
            arbitration_id=self.can_id,
            data=byte_out,
            is_extended_id=False,
        )

    def mit_ctrl(
        self,
        position: float,
        velocity: float,
        kp_pos: float,
        kd_pos: float,
        tff: float,
    ) -> can.Message | None:
        """
        MIT control command for the motor

        Args:
            position (float): target position in radians
            velocity (float): target velocity in radians per second
            kp_pos (float): position proportional gain
            kd_pos (float): position derivative gain
            tff (float): feedforward torque

        Returns:
            can.Message | None: the CAN message to send to the motor
        """
        pos_mapped = _map_range(position, -12.5, 12.5, 16)
        pos_bytes = struct.pack(">H", pos_mapped)

        vel_mapped = _map_range(velocity, -18.0, 18.0, 12)
        if vel_mapped & 0x0FFF != vel_mapped:
            return None
        vel_bytes = struct.pack(">H", vel_mapped)

        kp_pos_mapped = _map_range(kp_pos, 0.0, 500.0, 12)
        if kp_pos_mapped & 0x0FFF != kp_pos_mapped:
            return None
        kp_pos_bytes = struct.pack(">H", kp_pos_mapped)

        kd_pos_mapped = _map_range(kd_pos, 0.0, 50.0, 9)
        if kd_pos_mapped & 0x01FF != kd_pos_mapped:
            return None
        kd_pos_bytes = struct.pack(">H", kd_pos_mapped)

        tff_mapped = _map_range(tff, -30.0, 30.0, 12)
        if tff_mapped & 0x0FFF != tff_mapped:
            return None
        tff_bytes = struct.pack(">H", tff_mapped)

        byte_out = b""
        byte_out += (
            (0x00 << 5) | ((kp_pos_bytes[0] & 0x0F) << 1) | (kp_pos_bytes[1] >> 7)
        ).to_bytes(length=1, byteorder="big")
        byte_out += (
            ((kp_pos_bytes[1] & 0x7F) << 1) | (kd_pos_bytes[0] & 0x01)
        ).to_bytes(length=1, byteorder="big")
        byte_out += kd_pos_bytes[1].to_bytes(length=1, byteorder="big")  # 2
        byte_out += pos_bytes  # 3-4
        byte_out += (((vel_bytes[0] & 0x0F) << 4) | (vel_bytes[1] >> 4)).to_bytes(
            length=1, byteorder="big"
        )  # 5
        byte_out += (((vel_bytes[1] & 0x0F) << 4) | (tff_bytes[0] & 0x0F)).to_bytes(
            length=1, byteorder="big"
        )  # 6
        byte_out += tff_bytes[1].to_bytes(length=1, byteorder="big")  # 7

        return can.Message(
            arbitration_id=self.can_id,
            data=byte_out,
            is_extended_id=False,
        )

    def duty_ctrl(self, duty: float) -> can.Message | None:
        """
        Duty cycle control command for the motor

        Args:
            duty (float): target duty cycle, range [-1.0, 1.0]

        Returns:
            can.Message | None: CAN message to send to the motor
        """
        # Validate duty cycle range
        if duty < -1.0 or duty > 1.0:
            return None

        byte_out = b""
        # First byte: 0b100xxxxx (0x80) for duty control mode + 0x01 for ack
        byte_out += ((0x04 << 5) | 0x01).to_bytes(
            length=1, byteorder="big"
        )  # 0, 0x04 for duty control, 0x01 for always ack

        # Add 4-byte float value for duty cycle
        byte_out += struct.pack(">f", duty)  # 1-4 bytes

        return can.Message(
            arbitration_id=self.can_id,
            data=byte_out,
            is_extended_id=False,
        )

    def on_response(self, msg: can.Message) -> float | None:
        """
        Decode the response message from the motor

        Args:
            msg (can.Message): the response message from the motor

        Returns:
            float | None: the decoded result from the message
        """
        if (
            msg.arbitration_id == self.can_id and msg.data[0] & 0xE0 == 0x20
        ):  # motion response
            error_code = msg.data[0] & 0x1F
            pos_mapped = struct.unpack(">H", msg.data[1:3])[0]
            vel_mapped = (msg.data[3] << 4) | (msg.data[4] >> 4)
            tq_mapped = ((msg.data[4] & 0x0F) << 8) | msg.data[5]
            self.state.position = _unmap_range(pos_mapped, -12.5, 12.5, 16)
            self.state.velocity = _unmap_range(vel_mapped, -18.0, 18.0, 12)
            self.state.torque = _unmap_range(tq_mapped, -30.0, 30.0, 12)
            self.state.error = {i.code: i for i in OD_ERRORS}.get(error_code, None)
            self.state.temp_rotor = msg.data[6] / 2.0 - 25.0
            return None
        if (
            msg.arbitration_id == self.can_id and msg.data[0] & 0xE0 == 0xA0
        ):  # VECS-style response
            error_code = msg.data[0] & 0x1F
            self.state.error = {i.code: i for i in OD_ERRORS}.get(error_code, None)
            self.state.params[
                OdMotorState.from_id(msg.data[1] + 0xE0)
            ] = OdMotorState.from_raw(
                msg.data[2:],
                OdMotorState.from_id(msg.data[1] + 0xE0),
            )
        elif msg.arbitration_id == self.can_id | 0x100:
            self.state.params[
                OdMotorState.from_id(msg.data[0])
            ] = OdMotorState.from_raw(
                msg.data[2:],
                OdMotorState.from_id(msg.data[0]),
            )
        elif (
            msg.arbitration_id == 0x7FF
            and ((msg.data[0] << 8) | msg.data[1]) == self.can_id
            and msg.dlc == 4
            and msg.data[2] == 0x01
        ):
            if msg.data[3] == 0x07:
                self.state.lock_state = False
            elif msg.data[3] == 0x08:
                self.state.lock_state = True
        return None

    def state_decode(self, msg: can.Message) -> OdMotorJointState | None:
        """
        The decoder for the state message from the motor

        Args:
            msg (can.Message): the state message from the motor

        Returns:
            OdMotorJointState | None: the decoded state from the message, or None if not applicable
        """
        if (
            msg.arbitration_id == self.can_id
            and msg.dlc == 7
            and msg.data[0] & 0xE0 == 0x20
        ):  # motion response
            error_code = msg.data[0] & 0x1F
            pos_mapped = struct.unpack(">H", msg.data[1:3])[0]
            vel_mapped = (msg.data[3] << 4) | (msg.data[4] >> 4)
            tq_mapped = ((msg.data[4] & 0x0F) << 8) | msg.data[5]
            return OdMotorJointState(
                position=_unmap_range(pos_mapped, -12.5, 12.5, 16),
                velocity=_unmap_range(vel_mapped, -18.0, 18.0, 12),
                torque=_unmap_range(tq_mapped, -30.0, 30.0, 12),
                temperature=msg.data[6] * 0.5 - 25,
                error={i.code: i for i in OD_ERRORS}.get(error_code, None),
            )

    def cmd_decode(self, msg: can.Message) -> OdMotorCmd | None:
        """
        The decoder for the command message from the motor

        Args:
            msg (can.Message): the command message from the motor

        Returns:
            OdMotorCmd | None: the decoded command from the message, or None if not applicable
        """
        if msg.arbitration_id != self.can_id:
            return None
        mode = msg.data[0] >> 5
        if mode == 0x00:
            if msg.dlc != 8:
                return None
            kp_int_ = ((msg.data[0] & 0x1F) << 8) | (msg.data[1] >> 1)
            kd_int_ = ((msg.data[1] & 0x01) << 8) | msg.data[2]
            pos_int_ = (msg.data[3] << 8) | msg.data[4]
            spd_int_ = (msg.data[5] << 4) | (msg.data[6] >> 4)
            torque_int_ = ((msg.data[6] & 0x0F) << 8) | msg.data[7]
            return OdMotorCmd(
                mode=ControlMode.MIT,
                kp_pos=_unmap_range(kp_int_, 0.0, 500.0, 12),
                kd_pos=_unmap_range(kd_int_, 0.0, 50.0, 9),
                position=_unmap_range(pos_int_, -12.5, 12.5, 16),
                velocity=_unmap_range(spd_int_, -18.0, 18.0, 12),
                tff=_unmap_range(torque_int_, -30.0, 30.0, 12),
            )
        elif mode == 0x01:
            if msg.dlc != 8:
                return None
            pos_buf = [
                (msg.data[0] & 0x1F) << 3 | ((msg.data[1] & 0xE0) >> 5),
                ((msg.data[1] & 0x1F) << 3) | ((msg.data[2] & 0xE0) >> 5),
                ((msg.data[2] & 0x1F) << 3) | ((msg.data[3] & 0xE0) >> 5),
                ((msg.data[3] & 0x1F) << 3) | ((msg.data[4] & 0xE0) >> 5),
            ]
            spd_int_ = (
                (msg.data[4] & 0x1F) << 10
                | msg.data[5] << 2
                | (msg.data[6] & 0xC0) >> 6
            )
            cur_int_ = (msg.data[6] & 0x3F) << 6 | ((msg.data[7]) & 0xFC) >> 2
            ret_state_ = msg.data[7] & 0x03
            if ret_state_ not in [0x00, 0x01]:
                return None
            return OdMotorCmd(
                mode=ControlMode.POSITION,
                position=struct.unpack(">f", bytes(pos_buf))[0] * 3.14 / 180.0,
                velocity=spd_int_ * 0.1 * 2 * 3.14 / 60.0,
                current_thres=cur_int_ * 0.1,
            )
        elif mode == 0x02:
            if msg.dlc != 7:
                return None
            if msg.data[0] & 0x1F not in [0x00, 0x01]:
                return None
            return OdMotorCmd(
                mode=ControlMode.VELOCITY,
                velocity=struct.unpack(">f", msg.data[1:5])[0] * 2 * 3.14 / 60.0,
                current_thres=(msg.data[5] << 8 | msg.data[6]) * 0.1,
            )
        else:
            return None

    def message_decode(self, msg: can.Message) -> OdMotorJointState | OdMotorCmd | None:
        """
        The decoder for the message from the motor

        Args:
            msg (can.Message): the message from the motor

        Returns:
            OdMotorJointState | OdMotorCmd | None: the decoded message from the motor, or None if not applicable
        """
        return self.state_decode(msg) or self.cmd_decode(msg)


if __name__ == "__main__":
    import threading

    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float32

    pos_target = 0  # 位置倍数
    mode = ControlMode.INVALID

    def keyboard_listener():
        from pynput import keyboard

        global pos_target, mode

        def on_press(key):
            global pos_target, mode
            try:
                if key.char == "q":
                    pos_target += 0.1
                elif key.char == "e":
                    pos_target -= 0.1
                elif key.char == "a":
                    pos_target += 0.05
                elif key.char == "d":
                    pos_target -= 0.05
                elif key.char == "z":
                    pos_target += 0.01
                elif key.char == "c":
                    pos_target -= 0.01
                elif key.char == "m":
                    mode = ControlMode.MIT
                    print("Switched to MIT control mode")
                elif key.char == "p":
                    mode = ControlMode.POSITION
                    print("Switched to position control mode")
            except AttributeError:
                pass

        with keyboard.Listener(on_press=on_press) as listener:
            listener.join()

    rclpy.init()
    node = Node("od_motor_interface")
    cmd_pub = node.create_publisher(Float32, "send", 10)
    fb_pub = node.create_publisher(Float32, "recv", 10)
    t = threading.Thread(target=rclpy.spin, args=(node,))
    t.start()
    kb_thread = threading.Thread(target=keyboard_listener, daemon=True)
    kb_thread.start()

    try:
        channel = "can0"
        can_id = 0x07
        with can.interface.Bus(channel=channel, interface="socketcan") as bus:
            motor = OdMotorParser(can_id)
            notifier = can.Notifier(bus, [motor.on_response])
            send_msg = Float32()
            recv_msg = Float32()
            motor.init_params(bus, wait=0.01)
            print("键盘控制: q/e ±0.1, a/d ±0.05, z/c ±0.01")
            print()
            print()
            while True:
                # bus.send(motor.vel_ctrl(math.pi * 3))
                # pos = math.sin(time.time() * math.pi / 2) * math.pi
                # pos = math.pi * 2 * pos_target
                pos = pos_target
                if mode == ControlMode.MIT:
                    bus.send(motor.mit_ctrl(pos, 0, 2.5, 0.02, 0))
                elif mode == ControlMode.POSITION:
                    bus.send(motor.pos_ctrl(pos, 10 * math.pi, 3))
                elif mode == ControlMode.INVALID:
                    pass

                # send_msg.data = float(pos)
                # cmd_pub.publish(send_msg)

                # 光标上移2行并刷新显示
                print(
                    f"\033[2A\033[KTarget: pos_target={pos_target:+.3f}  pos_cmd={pos:+.3f}"
                )
                if motor.state.position is not None:
                    print(
                        f"\033[KMotor:  pos={motor.state.position:+.3f}  vel={motor.state.velocity:+.3f}  tor={motor.state.torque:+.3f}"
                    )
                else:
                    print("\033[KMotor:  (no feedback)")

                time.sleep(0.01)
            # breakpoint()
    except KeyboardInterrupt:
        rclpy.shutdown()
        t.join()
