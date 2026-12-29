"""解析 controller 传给单个 PiPER 驱动的 TOML 配置。此过程不访问硬件。"""

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    import tomli as tomllib

from . import ARM_DOF, DEFAULT_ARM_COMMAND_FREQUENCY_HZ, DEFAULT_ARM_CONTROLLER, DRIVER_NAME
from .kinematics import DEFAULT_TCP_POSE, validate_pose7

DEFAULT_CONTROL_FREQUENCY_HZ = 250.0


class ConfigError(RuntimeError):
    """配置内容不满足当前 PiPER 驱动的要求。"""


@dataclass(frozen=True, slots=True)
class ChannelConfig:
    channel_type: str
    dof: int
    publish_states: tuple[str, ...]
    control_frequency_hz: float
    mode: str


@dataclass(frozen=True, slots=True)
class MotionConfig:
    limits_report: Path
    controller: str = DEFAULT_ARM_CONTROLLER
    allow_enable: bool = False
    gripper_effort_nm: float | None = None
    gripper_max_width_m: float | None = None
    home_on_start: bool = False
    home_on_exit: bool = False
    record_sent_actions: bool = False
    record_home_training_actions: bool = False
    gripper_width_and_enable: bool = False


@dataclass(frozen=True, slots=True)
class KinematicsConfig:
    # Flange -> TCP: xyz in metres, quaternion in xyzw order.
    tcp_pose: tuple[float, ...] = DEFAULT_TCP_POSE


@dataclass(frozen=True, slots=True)
class RuntimeConfig:
    device_id: str
    interface: str
    bus_root: str
    arm: ChannelConfig | None
    gripper: ChannelConfig | None
    motion: MotionConfig | None = None
    kinematics: KinematicsConfig = field(default_factory=KinematicsConfig)


def load_runtime_config(
    *,
    config: Path | None = None,
    config_inline: str | None = None,
) -> RuntimeConfig:
    """从文件或内联 TOML 读取配置。两种来源必须且只能提供一种。"""
    if (config is None) == (config_inline is None):
        raise ConfigError("run requires exactly one of --config or --config-inline")

    text = Path(config).read_text(encoding="utf-8") if config is not None else config_inline or ""
    try:
        data = tomllib.loads(text)
    except tomllib.TOMLDecodeError as exc:
        raise ConfigError(f"invalid TOML: {exc}") from exc
    return parse_runtime_config(data)


def parse_runtime_config(data: dict[str, Any]) -> RuntimeConfig:
    """将单个设备配置转换为运行参数。同时检查当前已实现的能力。"""
    if "devices" in data:
        raise ConfigError("expected one device config, not a project config with [[devices]]")
    driver = _required_string(data, "driver")
    if driver != DRIVER_NAME:
        raise ConfigError(f'expected driver = "{DRIVER_NAME}", got "{driver}"')

    device_id = _required_string(data, "id")
    interface = _required_string(data, "interface")
    bus_root = _required_string(data, "bus_root")
    motion = _parse_motion(data.get("motion"))
    raw_channels = data.get("channels")
    if not isinstance(raw_channels, list) or not raw_channels:
        raise ConfigError("at least one [[channels]] entry is required")

    channels: dict[str, ChannelConfig] = {}
    seen: set[str] = set()
    for raw in raw_channels:
        if not isinstance(raw, dict):
            raise ConfigError("each [[channels]] entry must be a table")
        channel_type = _required_string(raw, "channel_type")
        if channel_type not in {"arm", "gripper"}:
            raise ConfigError(f'unsupported channel_type "{channel_type}"')
        if channel_type in seen:
            raise ConfigError(f'duplicate channel_type "{channel_type}"')
        seen.add(channel_type)
        enabled = raw.get("enabled", True)
        if not isinstance(enabled, bool):
            raise ConfigError(f"{channel_type}: enabled must be a boolean")
        if not enabled:
            continue
        channels[channel_type] = _parse_channel(raw, channel_type, motion=motion)

    if not channels:
        raise ConfigError('no enabled "arm" or "gripper" channel; nothing to run')
    if motion is not None and "arm" not in channels:
        raise ConfigError("motion requires an enabled arm channel")
    if motion and motion.gripper_effort_nm is not None and "gripper" not in channels:
        raise ConfigError("gripper_effort_nm requires an enabled gripper channel")
    return RuntimeConfig(
        device_id=device_id,
        interface=interface,
        bus_root=bus_root,
        arm=channels.get("arm"),
        gripper=channels.get("gripper"),
        motion=motion,
        kinematics=_parse_kinematics(data.get("kinematics")),
    )


def _parse_channel(raw: dict[str, Any], channel_type: str, *, motion=None) -> ChannelConfig:
    if raw.get("kind", "robot") != "robot":
        raise ConfigError(f'{channel_type}: kind must be "robot"')

    expected_dof = ARM_DOF if channel_type == "arm" else 1
    dof = raw.get("dof", expected_dof)
    if type(dof) is not int or dof != expected_dof:
        raise ConfigError(f"{channel_type}: dof must be {expected_dof}")

    # disabled 不消费目标、不回位或断电;退出跟随后由运行时保持实测位置。
    mode = raw.get("mode", "disabled")
    writable = motion and (channel_type == "arm" or motion.gripper_effort_nm is not None)
    modes = ("disabled", "command-following") if writable else ("disabled",)
    if mode not in modes:
        raise ConfigError(
            f"{channel_type}: accepted modes are {modes}; motion requires [motion] enabled=true"
        )

    states = raw.get("publish_states")
    supported_states = (
        ("joint_position", "end_effector_pose") if channel_type == "arm" else ("parallel_position",)
    )
    if not isinstance(states, list) or not states:
        raise ConfigError(f"{channel_type}: publish_states must be a non-empty list")
    for state in states:
        if state not in supported_states:
            raise ConfigError(f"{channel_type}: publish_states only supports {supported_states}")
    if len(states) != len(set(states)):
        raise ConfigError(f"{channel_type}: duplicate publish_states")

    frequency = raw.get("control_frequency_hz")
    if frequency is None:
        frequency = DEFAULT_ARM_COMMAND_FREQUENCY_HZ if writable else DEFAULT_CONTROL_FREQUENCY_HZ
    if (
        isinstance(frequency, bool)
        or not isinstance(frequency, int | float)
        or not math.isfinite(frequency)
        or frequency <= 0
    ):
        raise ConfigError(f"{channel_type}: control_frequency_hz must be a positive finite number")
    if channel_type == "arm" and motion and not 20 <= frequency <= 250:
        raise ConfigError("arm motion control_frequency_hz must be in 20..250 Hz")

    return ChannelConfig(
        channel_type=channel_type,
        dof=dof,
        publish_states=tuple(states),
        control_frequency_hz=float(frequency),
        mode=mode,
    )


def _parse_motion(raw) -> MotionConfig | None:
    if raw is None:
        return None
    if not isinstance(raw, dict):
        raise ConfigError("motion must be a table")
    unknown = set(raw) - {
        "enabled",
        "limits_report",
        "controller",
        "allow_enable",
        "gripper_effort_nm",
        "gripper_max_width_m",
        "home_on_start",
        "home_on_exit",
        "record_sent_actions",
        "record_home_training_actions",
        "gripper_width_and_enable",
    }
    if unknown:
        raise ConfigError(f"unknown motion options: {sorted(unknown)}")
    enabled = raw.get("enabled", False)
    if type(enabled) is not bool:
        raise ConfigError("motion.enabled must be a boolean")
    if not enabled:
        return None
    report = Path(_required_string(raw, "limits_report"))
    if not report.is_absolute():
        raise ConfigError("motion.limits_report must be an absolute path")
    controller = raw.get("controller", DEFAULT_ARM_CONTROLLER)
    if controller not in ("js", "move_j"):
        raise ConfigError(
            "motion.controller must be js or move_j; per-joint MIT is not implemented"
        )
    allow_enable = raw.get("allow_enable", False)
    if type(allow_enable) is not bool:
        raise ConfigError("motion.allow_enable must be a boolean")
    effort = raw.get("gripper_effort_nm")
    if "gripper_effort_nm" in raw and (
        type(effort) not in (float, int) or not 0.001 <= effort <= 5.0
    ):
        raise ConfigError("motion.gripper_effort_nm must be in 0.001..5.0 N m")
    width = raw.get("gripper_max_width_m")
    if "gripper_max_width_m" in raw:
        if type(width) not in (float, int) or not 0 < width <= 0.1:
            raise ConfigError("motion.gripper_max_width_m must be in (0, 0.1] m")
        if effort is None:
            raise ConfigError("gripper_max_width_m requires gripper_effort_nm")
    home_flags = [raw.get(name, False) for name in ("home_on_start", "home_on_exit")]
    if any(type(value) is not bool for value in home_flags):
        raise ConfigError("motion.home_on_start and motion.home_on_exit must be booleans")
    record = raw.get("record_sent_actions", False)
    if type(record) is not bool:
        raise ConfigError("motion.record_sent_actions must be a boolean")
    record_home = raw.get("record_home_training_actions", False)
    if type(record_home) is not bool:
        raise ConfigError("motion.record_home_training_actions must be a boolean")
    if record_home and (not record or effort is None):
        raise ConfigError("record_home_training_actions requires sent actions and gripper control")
    width_and_enable = raw.get("gripper_width_and_enable", False)
    if type(width_and_enable) is not bool or (width_and_enable and effort is None):
        raise ConfigError("gripper_width_and_enable must be a boolean and requires gripper_effort_nm when enabled")
    return MotionConfig(
        report, controller, allow_enable, effort, width, *home_flags, record, record_home,
        width_and_enable,
    )


def _required_string(data: dict[str, Any], key: str) -> str:
    value = data.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ConfigError(f'"{key}" must be a non-empty string')
    return value


def _parse_kinematics(raw) -> KinematicsConfig:
    if raw is None:
        return KinematicsConfig()
    if not isinstance(raw, dict) or set(raw) - {"tcp_pose"}:
        raise ConfigError("kinematics must be a table containing only tcp_pose")
    pose = raw.get("tcp_pose", KinematicsConfig().tcp_pose)
    if not isinstance(pose, list | tuple):
        raise ConfigError("kinematics.tcp_pose must be xyz(m) + quaternion(xyzw)")
    try:
        return KinematicsConfig(validate_pose7(pose))
    except ValueError as exc:
        raise ConfigError(f"kinematics.tcp_pose: {exc}") from exc
