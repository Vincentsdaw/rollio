"""六轴位置目标检查与五次多项式轨迹;本模块不连接 CAN、不使能电机。

设备报告是软件检查的输入,不是碰撞检测或机械安全认证。
有限轨迹按设备报告的速度/加速度验算;发送增量参考 Nero 流程,阈值由用户指定。
"""

import math
from dataclasses import dataclass

from .backend import joint_positions_to_sdk
from .inspection import _version

# Same increment policy as Nero runtime/arm.py, with the user's explicit
# 7-degree setting. Nero itself still uses 5 degrees. Not a feedback gate.
MAX_COMMAND_JOINT_DELTA_RAD = math.radians(7)


class MotionError(RuntimeError):
    """拒绝目标或中止命令发送,并给调用方可读的原因。"""


def _number(value, name: str, *, positive: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise MotionError(f"{name}: expected a finite number")
    if not math.isfinite(value) or (positive and value <= 0):
        raise MotionError(f"{name}: expected a {'positive ' if positive else ''}finite number")
    return float(value)


def _six(values, name: str) -> tuple[float, ...]:
    if not isinstance(values, (list, tuple)) or len(values) != 6:
        raise MotionError(f"{name}: expected exactly six joint angles")
    return tuple(_number(v, f"{name}[{i}]") for i, v in enumerate(values, 1))


def clamp_joint_step(target, reference) -> tuple[float, ...]:
    """Nero's per-send p_des clamp, with the previous sent target as reference.

    The first send uses measured q. The original goal remains in the caller's
    cache so subsequent sends can continue toward it. No feedback-error stop.
    """
    desired = _six(target, "command")
    previous = _six(reference, "command reference")
    return tuple(
        ref + max(-MAX_COMMAND_JOINT_DELTA_RAD, min(MAX_COMMAND_JOINT_DELTA_RAD, q - ref))
        for q, ref in zip(desired, previous, strict=True)
    )


@dataclass(frozen=True, slots=True)
class JointLimits:
    interface: str
    firmware: str
    minimum: tuple[float, ...]
    maximum: tuple[float, ...]
    velocity: tuple[float, ...]
    acceleration: tuple[float, ...]

    @classmethod
    def from_report(cls, report: dict, interface: str):
        """只接受六轴实测报告字段;夹爪查询缺失不阻止机械臂规划。"""
        try:
            if report["interface"] != interface:
                raise MotionError("limits report belongs to a different CAN interface")
            firmware = report["firmware"]
            version = _version(firmware)
            if version is None or version < (1, 8, 8):
                raise MotionError("limits report requires firmware >= S-V1.8-8")
            joints = report["joints"]
            if not isinstance(joints, list) or len(joints) != 6:
                raise MotionError("limits report requires all six joints")
            lower, upper, velocity, acceleration = [], [], [], []
            for i, joint in enumerate(joints, 1):
                if type(joint["joint"]) is not int or joint["joint"] != i:
                    raise MotionError("limits report must list joints 1..6 in order")
                angle = joint["angle_speed"]
                lo = _number(angle["min_position_rad"], f"joint {i} minimum")
                hi = _number(angle["max_position_rad"], f"joint {i} maximum")
                if not -2 * math.pi <= lo < hi <= 2 * math.pi:
                    raise MotionError(f"joint {i}: unusable reported angle range")
                lower.append(lo)
                upper.append(hi)
                velocity.append(
                    _number(angle["max_velocity_rad_s"], f"joint {i} speed", positive=True)
                )
                acceleration.append(
                    _number(
                        joint["acceleration"]["max_acceleration_rad_s2"],
                        f"joint {i} acceleration",
                        positive=True,
                    )
                )
            return cls(
                interface,
                firmware,
                tuple(lower),
                tuple(upper),
                tuple(velocity),
                tuple(acceleration),
            )
        except (KeyError, TypeError) as exc:
            raise MotionError(f"incomplete or malformed joint limits report: {exc}") from exc

    def check(self, values, name="target") -> tuple[float, ...]:
        positions = _six(values, name)
        violations = []
        for i, (q, lo, hi) in enumerate(zip(positions, self.minimum, self.maximum, strict=True), 1):
            if not lo - 1e-12 <= q <= hi + 1e-12:
                violations.append(
                    f"joint {i} angle {q:.6f} rad ({math.degrees(q):.3f} deg) "
                    f"outside [{lo:.6f}, {hi:.6f}] rad "
                    f"([{math.degrees(lo):.3f}, {math.degrees(hi):.3f}] deg)"
                )
        if violations:
            raise MotionError(f"{name}: " + "; ".join(violations))
        return positions

    def quantize(self, values, name="target", *, check_bounds=True) -> tuple[float, ...]:
        """Encode six finite angles; Home may preserve out-of-range measured starts."""
        validate = self.check if check_bounds else _six
        positions = validate(values, name)
        return validate(
            tuple(math.radians(v * 0.001) for v in joint_positions_to_sdk(positions)),
            f"encoded {name}",
        )

    def clip(self, values, name="target") -> tuple[float, ...]:
        """Bound outgoing targets; never alter or reject measured feedback angles."""
        positions = _six(values, name)
        raw = joint_positions_to_sdk(
            tuple(
                min(hi, max(lo, q))
                for q, lo, hi in zip(positions, self.minimum, self.maximum, strict=True)
            )
        )
        scale = 180_000 / math.pi
        # Round only to wire ticks inside the interval: nearest rounding at
        # a non-wire-aligned bound could otherwise produce an outside target.
        bounded = tuple(
            min(math.floor(hi * scale + 1e-9), max(math.ceil(lo * scale - 1e-9), q))
            for q, lo, hi in zip(raw, self.minimum, self.maximum, strict=True)
        )
        return self.check(tuple(math.radians(q * 0.001) for q in bounded), name)


@dataclass(frozen=True, slots=True)
class JointTrajectory:
    limits: JointLimits
    start: tuple[float, ...]
    target: tuple[float, ...]
    duration_s: float
    allow_outside_start: bool = False

    @classmethod
    def plan(
        cls,
        limits: JointLimits,
        start,
        target,
        duration_s: float = 3.0,
        *,
        allow_outside_start=False,
    ):
        start = limits.quantize(start, "start feedback", check_bounds=False)
        target = limits.quantize(target)
        duration = _number(duration_s, "duration_s", positive=True)
        if not 0.5 <= duration <= 30:
            raise MotionError("motion duration must be in 0.5..30 seconds")
        for i, (a, b, vmax, amax) in enumerate(
            zip(start, target, limits.velocity, limits.acceleration, strict=True), 1
        ):
            delta = abs(b - a)
            # s(u)=10u^3 - 15u^4 + 6u^5: max s'=1.875, max |s''|=10/√3.
            if 1.875 * delta / duration > vmax + 1e-12:
                raise MotionError(
                    f"joint {i}: target profile exceeds velocity limit; increase duration"
                )
            if (10 / math.sqrt(3)) * delta / duration**2 > amax + 1e-12:
                raise MotionError(
                    f"joint {i}: target profile exceeds acceleration limit; increase duration"
                )
        return cls(limits, start, target, duration, allow_outside_start)

    def sample(self, elapsed_s: float) -> tuple[float, ...]:
        elapsed_s = _number(elapsed_s, "elapsed_s")
        u = min(1.0, max(0.0, elapsed_s / self.duration_s))
        blend = 10 * u**3 - 15 * u**4 + 6 * u**5
        return self.limits.clip(
            tuple(a + (b - a) * blend for a, b in zip(self.start, self.target, strict=True)),
        )

    def describe(self) -> dict:
        return {
            "start_rad": self.start,
            "target_rad": self.target,
            "delta_deg": [
                math.degrees(b - a) for a, b in zip(self.start, self.target, strict=True)
            ],
            "duration_s": self.duration_s,
            "peak_target_velocity_rad_s": [
                1.875 * abs(b - a) / self.duration_s
                for a, b in zip(self.start, self.target, strict=True)
            ],
            "peak_target_acceleration_rad_s2": [
                (10 / math.sqrt(3)) * abs(b - a) / self.duration_s**2
                for a, b in zip(self.start, self.target, strict=True)
            ],
        }


@dataclass(frozen=True, slots=True)
class LimitEntryPlan:
    """A valid fixed MOVE J target derived from near-boundary measurements.

    This is a firmware-planned point move, not a host-interpolated quintic.
    The measured start stays unchanged and is never sent as a command.
    No collision checking is provided by the reported joint limits.
    """

    limits: JointLimits
    start: tuple[float, ...]
    target: tuple[float, ...]
    corrected_joints: tuple[int, ...]
    timeout_s: float
    speed_percent: int = 1

    @classmethod
    def plan(cls, limits: JointLimits, start, timeout_s: float = 10.0):
        measured = _six(start, "start feedback")
        timeout = _number(timeout_s, "timeout_s", positive=True)
        if not 1 <= timeout <= 30:
            raise MotionError("limit-entry timeout must be in 1..30 seconds")
        target = list(measured)
        corrected = []
        for i, (q, lo, hi) in enumerate(zip(measured, limits.minimum, limits.maximum, strict=True)):
            # A target margin, not an encoder offset or a relaxed command limit.
            margin = min(math.radians(0.5), (hi - lo) / 4)
            if q < lo:
                target[i] = lo + margin
            elif q > hi:
                target[i] = hi - margin
            else:
                continue
            corrected.append(i + 1)
        if not corrected:
            raise MotionError("all measured joints are inside command limits; use move-joints")
        encoded_target = limits.quantize(target, "limit-entry target")
        return cls(limits, measured, encoded_target, tuple(corrected), timeout)

    def check_feedback(self, values):
        """Validate feedback without an invented position corridor.

        Corrected joints may start outside their command limits. Other joints
        still use the device-reported bounds, not a +/-0.25-degree drift gate.
        """
        positions = _six(values, "feedback")
        for i, q in enumerate(positions, 1):
            if i not in self.corrected_joints and not (
                self.limits.minimum[i - 1] - 1e-12 <= q <= self.limits.maximum[i - 1] + 1e-12
            ):
                raise MotionError(f"joint {i}: unchanged joint left command limits")
        return positions

    def describe(self) -> dict:
        return {
            "operation": "enter_command_limits",
            "measured_start_rad": self.start,
            "measured_start_deg": [math.degrees(q) for q in self.start],
            "target_rad": self.target,
            "target_deg": [math.degrees(q) for q in self.target],
            "delta_deg": [
                math.degrees(b - a) for a, b in zip(self.start, self.target, strict=True)
            ],
            "corrected_joints": self.corrected_joints,
            "speed_percent": self.speed_percent,
            "timeout_s": self.timeout_s,
            "planning": "firmware_MOVE_J_fixed_target",
            "notes": [
                "Measured start is preserved and never sent as a position target.",
                "All transmitted position targets stay inside the reported command limits.",
                "Speed percentage is a controller setting, not a verified rad/s bound.",
                "Timeout is a deadline, not a promised move duration.",
                "Reported joint limits do not establish collision clearance.",
            ],
        }
