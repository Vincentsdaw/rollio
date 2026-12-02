"""PiPER FK model, following NeroModel's URDF / Pinocchio / Pose7 boundary.

Only the modern S-V1.6-3+ model is bundled. q is six measured angles in rad;
the URDF already includes joint zero offsets: never apply them a second time.
The default endpoint is the gripper TCP, 133 mm along the local link6 +Z axis.
This module opens no CAN connection and sends no commands. Its model limits
are geometry metadata, never substitutes for device-reported command limits.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from importlib import resources

MODEL_PROFILE = "piper_S-V1.6-3_and_later"
BASE_FRAME = "base_link"
FLANGE_FRAME = "link6"
END_FRAME = "piper_gripper_tcp"
GRIPPER_TCP_DEPTH_M = 0.133
DEFAULT_TCP_POSE = (0.0, 0.0, GRIPPER_TCP_DEPTH_M, 0.0, 0.0, 0.0, 1.0)


def validate_joints(q: Sequence[float]) -> tuple[float, ...]:
    """Validate dimensions/finite values, without clipping measured angles."""
    if len(q) != 6:
        raise ValueError("FK requires exactly six measured joint angles (rad)")
    if any(isinstance(v, bool) or not isinstance(v, int | float) for v in q):
        raise ValueError("FK joint angles must be numbers, not booleans")
    if not all(math.isfinite(v) for v in q):
        raise ValueError("FK joint angles must be finite")
    return tuple(float(v) for v in q)


class PiperModel:
    """Fixed-base six-axis FK with the same public pose helpers as NeroModel.

    One instance owns mutable Pinocchio data and belongs to one loop/thread.
    Returning a copy keeps a later calculation from changing a previous pose.
    The local frame Jacobian shares this FK endpoint for the IK solver.
    Gravity compensation is not implemented here.
    """

    def __init__(self, *, with_gripper=True, tcp_pose=None):
        tcp = validate_pose7(DEFAULT_TCP_POSE if tcp_pose is None else tcp_pose)
        try:
            import numpy as np
            import pinocchio as pin
        except ImportError as exc:
            raise RuntimeError(
                "PiPER FK requires numpy and Pinocchio; run `uv sync` in robots/piper"
            ) from exc
        self._np = np
        self._pin = pin
        asset = resources.files("rollio_device_piper.assets").joinpath(
            "piper_no_gripper_description.urdf"
        )
        # Unlike a long-lived temporary path, as_file also works for zip resources.
        with resources.as_file(asset) as path:
            self.model = pin.buildModelFromUrdf(str(path))
        if self.model.nq != 6 or self.model.nv != 6:
            raise RuntimeError("PiPER FK requires a fixed-base six-axis URDF")
        names = list(self.model.names)[1:]
        if names != [f"joint{i}" for i in range(1, 7)]:
            raise RuntimeError(f"unexpected PiPER model joint order: {names}")
        flange_id = self.model.getFrameId(FLANGE_FRAME)
        if flange_id >= self.model.nframes:
            raise RuntimeError(f"PiPER URDF has no {FLANGE_FRAME} frame")
        self.tip_frame_id = flange_id
        if with_gripper:
            flange = self.model.frames[flange_id]
            rotation = pin.Quaternion(tcp[6], *tcp[3:6]).toRotationMatrix()
            offset = pin.SE3(rotation, np.array(tcp[:3]))
            self.tip_frame_id = self.model.addFrame(
                pin.Frame(
                    END_FRAME,
                    flange.parentJoint,
                    flange_id,
                    flange.placement * offset,
                    pin.FrameType.OP_FRAME,
                ),
                False,
            )
        self.data = self.model.createData()

    def forward_kinematics(self, q: Sequence[float]):
        """Return the selected endpoint in base_link as an independent Pinocchio SE3."""
        angles = self._np.asarray(validate_joints(q), dtype=float)
        self._pin.framesForwardKinematics(self.model, self.data, angles)
        return self.data.oMf[self.tip_frame_id].copy()

    def end_effector_pose7(self, q: Sequence[float]) -> list[float]:
        """Return [x,y,z,qx,qy,qz,qw], metres and unit quaternion (xyzw)."""
        pose = self.forward_kinematics(q)
        quat = self._pin.Quaternion(pose.rotation).normalized()
        return [*map(float, pose.translation), *map(float, quat.coeffs())]

    def frame_jacobian(self, q: Sequence[float]):
        """6x6 endpoint LOCAL Jacobian, paired with log6(FK(q).actInv(target))."""
        angles = self._np.asarray(validate_joints(q), dtype=float)
        return self._np.array(
            self._pin.computeFrameJacobian(
                self.model, self.data, angles, self.tip_frame_id, self._pin.ReferenceFrame.LOCAL
            ),
            dtype=float,
            copy=True,
        )


def validate_pose7(values: Sequence[float]) -> tuple[float, ...]:
    """Validate xyz(m)/quaternion(xyzw); normalize a finite nonzero quaternion."""
    if len(values) != 7:
        raise ValueError("target pose must contain xyz(m) and quaternion xyzw (seven values)")
    if any(isinstance(v, bool) or not isinstance(v, int | float) for v in values):
        raise ValueError("pose values must be numbers, not booleans")
    if not all(math.isfinite(v) for v in values):
        raise ValueError("pose values must be finite")
    norm = math.hypot(*values[3:])
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("pose quaternion must be finite and nonzero")
    if not math.isfinite(math.hypot(*values[:3])):
        raise ValueError("pose translation magnitude must be finite")
    return (*map(float, values[:3]), *(float(v / norm) for v in values[3:]))


def rpy_pose7(values: Sequence[float]) -> list[float]:
    """[x,y,z,roll,pitch,yaw] (m/rad), Rz(yaw) Ry(pitch) Rx(roll) -> Pose7."""
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise ValueError("expected six finite end-pose values (m/rad)")
    roll, pitch, yaw = (v * 0.5 for v in values[3:])
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        *values[:3],
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]


def pose_error(actual: Sequence[float], reference: Sequence[float]) -> tuple[float, float]:
    """Euclidean position error (m) and sign-invariant rotation angle (rad)."""
    for pose in (actual, reference):
        if len(pose) != 7 or not all(math.isfinite(v) for v in pose):
            raise ValueError("expected seven finite Pose7 values")
        if abs(math.hypot(*pose[3:]) - 1.0) > 1e-6:
            raise ValueError("Pose7 quaternion must have unit length")
    distance = math.dist(actual[:3], reference[:3])
    dot = abs(sum(a * b for a, b in zip(actual[3:], reference[3:], strict=True)))
    angle = 2 * math.acos(min(1.0, dot))
    return distance, angle
