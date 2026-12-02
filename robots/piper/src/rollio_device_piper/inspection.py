"""Read device-reported parameters with explicit, query-only SDK calls.

Responses are correlated by request time and motor number. Missing responses
remain missing; SDK software defaults and visualization ranges are not used.
"""

import contextlib
import math
import re
import sys
import time
from importlib import metadata

QUERY_COUNT = 14  # firmware + (angle/speed + acceleration) * 6 + gripper
QUERY_RETRY_S = 0.1


def _version(value):
    if not isinstance(value, str):
        return None
    match = re.fullmatch(r"S-V(\d+)\.(\d+)-(\d+)", value)
    return tuple(map(int, match.groups())) if match else None


def _report(interface):
    try:
        sdk_version = metadata.version("piper-sdk")
    except metadata.PackageNotFoundError:
        sdk_version = None
    return {
        "interface": interface,
        "sdk_version": sdk_version,
        "sdk_interface": "C_PiperInterface_V3",
        "firmware": None,
        "v3_minimum_met": None,
        "joints": [{"joint": i, "angle_speed": None, "acceleration": None} for i in range(1, 7)],
        "gripper": None,
        "complete": False,
        "issues": [],
    }


def _query(request, read, accept, deadline, slice_s):
    if time.monotonic() >= deadline:
        return None
    sent_at = time.time()
    request()
    until = min(deadline, time.monotonic() + slice_s)
    next_request = time.monotonic() + QUERY_RETRY_S
    while time.monotonic() < until:
        value = read()
        if accept(value, sent_at):
            return value
        if time.monotonic() >= next_request:
            request()
            next_request = time.monotonic() + QUERY_RETRY_S
        time.sleep(min(0.005, max(0, until - time.monotonic())))
    return None


def _fresh_response(value, sent_at):
    stamp = float(value.time_stamp)
    return math.isfinite(stamp) and sent_at <= stamp <= time.time()


def collect_device_info(
    piper, interface: str, timeout_s: float = 3.0, *, report: dict | None = None
) -> dict:
    """Query one connected SDK instance. No enabling, motion, or parameter writes."""
    if not math.isfinite(timeout_s) or timeout_s <= 0:
        raise ValueError("timeout_s must be positive and finite")
    if report is None:
        report = _report(interface)
    deadline = time.monotonic() + timeout_s
    slice_s = timeout_s / QUERY_COUNT
    firmware = _query(
        piper.SearchPiperFirmwareVersion,
        piper.GetPiperFirmwareVersion,
        lambda value, _: _version(value) is not None,
        deadline,
        slice_s,
    )
    version = _version(firmware)
    if version is None:
        report["issues"].append("firmware: no valid version response")
    else:
        report["firmware"] = firmware
        report["v3_minimum_met"] = version >= (1, 8, 8)
        if not report["v3_minimum_met"]:
            report["issues"].append("firmware is below the current V3 driver's minimum 1.8-8")

    for joint in report["joints"]:
        number = joint["joint"]
        angle = _query(
            lambda n=number: piper.SearchMotorMaxAngleSpdAccLimit(n, 0x01),
            piper.GetCurrentMotorAngleLimitMaxVel,
            lambda value, sent, n=number: (
                _fresh_response(value, sent)
                and value.current_motor_angle_limit_max_vel.motor_num == n
            ),
            deadline,
            slice_s,
        )
        if angle is None:
            report["issues"].append(f"joint {number}: angle/speed response missing")
        else:
            state = angle.current_motor_angle_limit_max_vel
            raw = {
                "min_angle_0_1_deg": state.min_angle_limit,
                "max_angle_0_1_deg": state.max_angle_limit,
                "max_joint_speed": state.max_joint_spd,
            }
            if not all(type(value) is int for value in raw.values()):
                report["issues"].append(f"joint {number}: malformed angle/speed values")
            else:
                speed_unit = None if version is None else (0.01 if version >= (1, 5, 8) else 0.001)
                joint["angle_speed"] = {
                    "raw": raw,
                    "min_position_rad": math.radians(state.min_angle_limit * 0.1),
                    "max_position_rad": math.radians(state.max_angle_limit * 0.1),
                    "max_velocity_rad_s": None
                    if speed_unit is None
                    else state.max_joint_spd * speed_unit,
                }
                if state.min_angle_limit >= state.max_angle_limit or state.max_joint_spd <= 0:
                    report["issues"].append(f"joint {number}: reported range/speed is not usable")
        acceleration = _query(
            lambda n=number: piper.SearchMotorMaxAngleSpdAccLimit(n, 0x02),
            piper.GetCurrentMotorMaxAccLimit,
            lambda value, sent, n=number: (
                _fresh_response(value, sent)
                and value.current_motor_max_acc_limit.joint_motor_num == n
            ),
            deadline,
            slice_s,
        )
        if acceleration is None:
            report["issues"].append(f"joint {number}: acceleration response missing")
        else:
            raw = acceleration.current_motor_max_acc_limit.max_joint_acc
            if type(raw) is not int or raw <= 0:
                report["issues"].append(f"joint {number}: acceleration value is not usable")
            else:
                joint["acceleration"] = {"raw": raw, "max_acceleration_rad_s2": raw * 0.001}

    gripper = _query(
        lambda: piper.ArmParamEnquiryAndConfig(
            param_enquiry=0x04,
            param_setting=0x00,
            data_feedback_0x48x=0x00,
            end_load_param_setting_effective=0x00,
            set_end_load=0x03,
        ),
        piper.GetGripperTeachingPendantParamFeedback,
        _fresh_response,
        deadline,
        slice_s,
    )
    if gripper is None:
        report["issues"].append("gripper: maximum stroke response missing")
    else:
        state = gripper.arm_gripper_teaching_param_feedback
        maximum_mm = state.max_range_config
        if type(maximum_mm) is not int:
            maximum_mm = None
        report["gripper"] = {
            "reported_max_stroke_mm": maximum_mm,
            "max_stroke_m": maximum_mm * 0.001 if maximum_mm in (70, 100) else None,
            "teaching_range_percent": state.teaching_range_per
            if type(state.teaching_range_per) is int
            else None,
            "teaching_friction": state.teaching_friction
            if type(state.teaching_friction) is int
            else None,
        }
        if maximum_mm not in (70, 100):
            report["issues"].append(
                "gripper: maximum stroke is invalid or unknown (expected 70 or 100 mm)"
            )
    report["complete"] = not report["issues"]
    return report


def inspect_device(interface: str, timeout_ms: int = 3000) -> dict:
    """Open CAN, query parameters, then disconnect even when a request fails."""
    piper = None
    report = _report(interface)
    try:
        with contextlib.redirect_stdout(sys.stderr):
            from piper_sdk import C_PiperInterface_V3

            piper = C_PiperInterface_V3(interface)
            piper.ConnectPort(piper_init=False)
            report = collect_device_info(piper, interface, timeout_ms / 1000, report=report)
    except Exception as exc:
        report["complete"] = False
        report["issues"].append(f"{type(exc).__name__}: {exc}")
    finally:
        if piper is not None:
            try:
                with contextlib.redirect_stdout(sys.stderr):
                    piper.DisconnectPort()
            except Exception as exc:
                report["complete"] = False
                report["issues"].append(f"disconnect: {exc}")
    return report


def format_report(report: dict) -> str:
    """A compact human-readable view of the same JSON report."""
    lines = [
        f"Interface: {report['interface']}",
        f"SDK: {report['sdk_version']}",
        f"Firmware: {report['firmware'] or 'not received'}",
        f"V3 firmware minimum met: {report['v3_minimum_met']}",
        "Joint  position range (rad)          max speed (rad/s)  max acceleration (rad/s^2)",
    ]
    for joint in report["joints"]:
        angle, acc = joint["angle_speed"], joint["acceleration"]
        bounds = (
            "missing"
            if angle is None
            else f"[{angle['min_position_rad']:.5f}, {angle['max_position_rad']:.5f}]"
        )
        speed = None if angle is None else angle["max_velocity_rad_s"]
        acceleration = None if acc is None else acc["max_acceleration_rad_s2"]
        lines.append(f"{joint['joint']:>5}  {bounds:<28} {speed!s:<18} {acceleration}")
    gripper = report["gripper"]
    maximum = "not received" if gripper is None else str(gripper["reported_max_stroke_mm"])
    lines.append(f"Gripper reported maximum stroke (mm): {maximum}")
    lines.append(f"Report complete: {report['complete']}")
    lines.extend(f"- {issue}" for issue in report["issues"])
    return "\n".join(lines)
