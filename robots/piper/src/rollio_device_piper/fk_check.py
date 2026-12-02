"""Read-only FK comparison, independent of ArmController and enable state."""

import math
import time

from .kinematics import BASE_FRAME, FLANGE_FRAME, MODEL_PROFILE, PiperModel, pose_error
from .kinematics_feedback import KinematicsBackend

# Diagnostic comparison thresholds, not a claim about hardware/TCP accuracy.
POSITION_TOLERANCE_M = 0.002
ROTATION_TOLERANCE_RAD = math.radians(0.5)
STATIONARY_TOLERANCE_RAD = math.radians(0.1)


def compare_samples(samples, model):
    if len(samples) < 3:
        raise ValueError("FK comparison requires at least three distinct samples")
    rows = []
    for sample in samples:
        calculated = model.end_effector_pose7(sample.joints.values)
        position_error, rotation_error = pose_error(calculated, sample.end_pose.values)
        rows.append(
            {
                "joint_timestamp_s": sample.joints.timestamp_s,
                "firmware_pose_timestamp_s": sample.end_pose.timestamp_s,
                "frame_skew_s": max(sample.frame_timestamps) - min(sample.frame_timestamps),
                "joints_rad": list(sample.joints.values),
                "model_pose7": calculated,
                "firmware_pose7": list(sample.end_pose.values),
                "position_error_m": position_error,
                "rotation_error_deg": math.degrees(rotation_error),
            }
        )
    # Range over the whole observation window, rather than adjacent-only drift.
    max_range = max(
        max(s.joints.values[i] for s in samples) - min(s.joints.values[i] for s in samples)
        for i in range(6)
    )
    stationary = max_range <= STATIONARY_TOLERANCE_RAD
    matches = all(
        row["position_error_m"] <= POSITION_TOLERANCE_M
        and row["rotation_error_deg"] <= math.degrees(ROTATION_TOLERANCE_RAD)
        for row in rows
    )
    issues = []
    if not stationary:
        issues.append("observed joint variation exceeds 0.1 deg; repeat with arm stationary")
    if not matches:
        issues.append("model/firmware pose difference exceeds the diagnostic thresholds")
    return {
        "read_only": True,
        "model_profile": MODEL_PROFILE,
        "base_frame": BASE_FRAME,
        "end_frame": FLANGE_FRAME,
        "pose7_order": ["x", "y", "z", "qx", "qy", "qz", "qw"],
        "translation_unit": "m",
        "stationary": stationary,
        "max_observed_joint_range_deg": math.degrees(max_range),
        "comparison_passed": stationary and matches,
        "comparison_issues": issues,
        "position_tolerance_m": POSITION_TOLERANCE_M,
        "rotation_tolerance_deg": math.degrees(ROTATION_TOLERANCE_RAD),
        "samples": rows,
        "notes": [
            "Firmware pose is received on 0x2A2..0x2A4, not SDK host-computed FK.",
            "Model endpoint is link6; gripper fingertip/TCP offset is not included.",
            "Modern S-V1.6-3+ geometry only; firmware is not queried or auto-detected.",
            "Bounded frame skew and observed stillness do not prove synchronized sampling.",
            "Thresholds check model agreement, not independently measured physical accuracy.",
        ],
    }


def collect_comparison(backend, model, *, timeout_s=5.0, clock=time.monotonic, wait=time.sleep):
    if not math.isfinite(timeout_s) or not 0.5 <= timeout_s <= 30:
        raise ValueError("FK timeout must be in 0.5..30 seconds")
    deadline = clock() + timeout_s
    samples = []
    previous_stamps = (0.0,) * 6
    next_sample = clock()
    while clock() < deadline:
        sample = backend.snapshot()
        if (
            sample is not None
            and clock() >= next_sample
            and all(a > b for a, b in zip(sample.frame_timestamps, previous_stamps, strict=True))
        ):
            samples.append(sample)
            previous_stamps = sample.frame_timestamps
            next_sample = clock() + 0.1
            if len(samples) == 3:
                return compare_samples(samples, model)
        wait(0.01)
    raise RuntimeError(
        "FK check timed out waiting for three fresh, close-in-time joint/end-pose groups "
        "(0x2A2..0x2A7); no control or stop command was sent"
    )


def check_fk(interface, *, timeout_s=5.0):
    # Dependency/model validation happens before opening any CAN connection.
    if not math.isfinite(timeout_s) or not 0.5 <= timeout_s <= 30:
        raise ValueError("FK timeout must be in 0.5..30 seconds")
    model = PiperModel(with_gripper=False)
    backend = KinematicsBackend.connect(interface)
    try:
        result = collect_comparison(backend, model, timeout_s=timeout_s)
        return {"interface": interface, **result}
    finally:
        backend.close()
