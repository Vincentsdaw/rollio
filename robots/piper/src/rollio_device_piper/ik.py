"""Local damped-least-squares IK, following rollio_device_nero.ik.

Pure calculation: no SDK, CAN, controller or implicit zero seed. Pose frame is
base_link -> gripper TCP; joint bounds come from a reviewed device report. PiPER's
six axes do not use Nero's seven-axis null-space anchor or AIRBOT pose mapping.
The caller distinguishes convergence from bounded partial-target acceptance.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .kinematics import PiperModel, pose_error, validate_pose7
from .motion import JointLimits

POSITION_TOLERANCE_M = 1e-4
ROTATION_TOLERANCE_RAD = 1e-4
MAX_ITERATIONS = 150
DAMPING = 1e-2
MAX_ITERATION_STEP_RAD = 0.1  # Numerical search step, never a motor command.


@dataclass(frozen=True, slots=True)
class IKResult:
    positions_rad: tuple[float, ...]
    converged: bool
    iterations: int
    position_error_m: float
    rotation_error_rad: float
    reason: str

    def describe(self) -> dict:
        return {
            "solution_rad": self.positions_rad,
            "converged": self.converged,
            "iterations": self.iterations,
            "position_error_m": self.position_error_m,
            "rotation_error_deg": math.degrees(self.rotation_error_rad),
            "reason": self.reason,
            "position_tolerance_m": POSITION_TOLERANCE_M,
            "rotation_tolerance_deg": math.degrees(ROTATION_TOLERANCE_RAD),
        }


def solve(
    piper: PiperModel,
    target_pose7,
    *,
    q0,
    limits: JointLimits,
    max_iter: int = MAX_ITERATIONS,
    damping: float = DAMPING,
    cancelled=None,
) -> IKResult:
    """Warm-start local IK from the supplied six-axis seed, without random restarts.

    Same LOCAL log6/frame-Jacobian pairing and damped normal equation as Nero.
    Jlog6 accounts for the derivative of the pose logarithm. Bounded trial
    iterates and backtracking keep the search inside measured device limits.
    Projecting trial iterates never makes an unachieved target successful:
    the final returned q is re-evaluated against separate position/angle tests.
    Nonconvergence returns the final bounded iterate, as in Nero. The caller
    validates it and reports remaining error separately from target acceptance.
    """
    target_values = validate_pose7(target_pose7)
    seed = limits.check(tuple(q0), "IK seed")
    if type(max_iter) is not int or not 1 <= max_iter <= 2000:
        raise ValueError("IK max_iter must be an integer in 1..2000")
    if (
        isinstance(damping, bool)
        or not isinstance(damping, (int, float))
        or not math.isfinite(damping)
        or not 1e-6 <= damping <= 1
    ):
        raise ValueError("IK damping must be finite and in 1e-6..1")
    np, pin = piper._np, piper._pin
    x, y, z, qx, qy, qz, qw = target_values
    target = pin.SE3(pin.Quaternion(qw, qx, qy, qz).toRotationMatrix(), np.array([x, y, z]))
    q = np.asarray(seed, dtype=float)
    lower = np.asarray(limits.minimum, dtype=float)
    upper = np.asarray(limits.maximum, dtype=float)
    identity = np.eye(6)

    def check_cancelled():
        if cancelled is not None and cancelled():
            raise RuntimeError("IK cancelled before motion")

    def evaluate(angles):
        transform = piper.forward_kinematics(angles.tolist())
        relative = transform.actInv(target)
        err = np.asarray(pin.log6(relative).vector, dtype=float)
        error_norm = math.hypot(*map(float, err))
        cost = error_norm * error_norm
        if not np.all(np.isfinite(err)) or not math.isfinite(cost):
            raise ValueError("IK pose error is not numerically finite")
        return relative, err, cost

    def result(iteration, reason):
        angles = limits.check(tuple(map(float, q)), "IK result")
        position, rotation = pose_error(piper.end_effector_pose7(angles), target_values)
        converged = position <= POSITION_TOLERANCE_M and rotation <= ROTATION_TOLERANCE_RAD
        return IKResult(
            angles, converged, iteration, position, rotation, "converged" if converged else reason
        )

    for iteration in range(max_iter + 1):
        check_cancelled()
        current = result(iteration, "iteration_limit")
        if current.converged or iteration == max_iter:
            return current
        relative, error, cost = evaluate(q)
        jac = np.asarray(
            pin.Jlog6(relative.inverse()) @ piper.frame_jacobian(q.tolist()), dtype=float
        )
        if jac.shape != (6, 6) or not np.all(np.isfinite(jac)):
            raise ValueError("IK Jacobian must be finite and 6x6")
        try:
            delta = np.linalg.solve(jac.T @ jac + damping * damping * identity, jac.T @ error)
        except np.linalg.LinAlgError:
            return result(iteration, "numerical_failure")
        if not np.all(np.isfinite(delta)):
            return result(iteration, "numerical_failure")
        largest = float(np.max(np.abs(delta)))
        if largest > MAX_ITERATION_STEP_RAD:
            delta *= MAX_ITERATION_STEP_RAD / largest
        # Bounds apply to mathematical trial iterates, never to the requested
        # Cartesian goal, measured seed, or a command after its FK check.
        for reduction in range(16):
            check_cancelled()
            trial = np.clip(q + delta * (0.5**reduction), lower, upper)
            _, _, trial_cost = evaluate(trial)
            if trial_cost < cost - 1e-18:
                q = trial
                break
        else:
            return result(iteration, "joint_limit_or_local_stagnation")
    raise AssertionError("unreachable")
