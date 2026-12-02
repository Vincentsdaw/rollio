"""One local, bounded TCP tracking step per fresh Cartesian command (no CAN)."""

import math

from .ik import POSITION_TOLERANCE_M, ROTATION_TOLERANCE_RAD, IKResult
from .kinematics import pose_error, validate_joints, validate_pose7
from .motion import MAX_COMMAND_JOINT_DELTA_RAD, MotionError

# Task-space metric: 1 radian of wrist error costs as much as 40 mm of TCP
# position error. This lets the wrist yield when position and angle conflict.
ANGULAR_LENGTH_M = 0.04
DAMPING_M = 0.025
MAX_TRACKING_LEAD_RAD = MAX_COMMAND_JOINT_DELTA_RAD
STEP_RAD = math.radians(1.0)  # Per fresh pose, not a physical velocity bound.


def _box_step(np, jac, error, lo, hi):
    """Solve a six-variable damped least squares problem with joint bounds."""
    h = jac.T @ jac + DAMPING_M**2 * np.eye(6)
    b = jac.T @ error
    step = np.zeros(6)
    # -1 = fixed at lower, +1 = fixed at upper; zero is a feasible start.
    active = np.zeros(6, dtype=int)
    for _ in range(24):
        free = active == 0
        grad = h @ step - b
        direction = np.zeros(6)
        if np.any(free):
            direction[free] = np.linalg.solve(h[np.ix_(free, free)], -grad[free])
        # Walk to the first blocking bound; solve again using the other axes.
        fraction, blocker, side = 1.0, None, 0
        for i, d in enumerate(direction):
            if d > 0 and step[i] + d > hi[i]:
                alpha, bound = (hi[i] - step[i]) / d, 1
            elif d < 0 and step[i] + d < lo[i]:
                alpha, bound = (lo[i] - step[i]) / d, -1
            else:
                continue
            if alpha < fraction:
                fraction, blocker, side = max(0.0, alpha), i, bound
        step = np.clip(step + fraction * direction, lo, hi)
        if blocker is not None:
            active[blocker] = side
            continue
        # KKT: a blocked axis can re-enter if that reduces the objective.
        violation = active * (h @ step - b)
        index = int(np.argmax(violation))
        if violation[index] <= 1e-12:
            break
        active[index] = 0
    return step


def track_pose(model, target_pose7, *, q0, measured, limits, cancelled=None):
    """Linearize at the previous encoded goal. Assess progress after encoding."""
    target = validate_pose7(target_pose7)
    seed = limits.check(q0, "tracking IK seed")
    measured = validate_joints(measured)  # Feedback itself can be outside command bounds.
    np, pin = model._np, model._pin
    q = np.array(seed)
    actual = np.asarray(measured)

    def check_cancelled():
        if cancelled is not None and cancelled():
            raise RuntimeError("tracking IK cancelled before motion")

    def result(candidate, reason):
        pos, rot = pose_error(model.end_effector_pose7(candidate), target)
        if not math.isfinite(math.hypot(pos, ANGULAR_LENGTH_M * rot)):
            raise MotionError("nonfinite tracking IK residual")
        done = pos <= POSITION_TOLERANCE_M and rot <= ROTATION_TOLERANCE_RAD
        return IKResult(
            candidate, done, int(candidate != seed), pos, rot, "converged" if done else reason
        )

    check_cancelled()
    previous = result(seed, "no_improving_step")
    if previous.converged:
        return previous
    pose = model.forward_kinematics(seed)
    target_rotation = pin.Quaternion(target[6], *target[3:6]).toRotationMatrix()
    # Both parts are expressed in the LOCAL TCP axes used by frame_jacobian.
    linear = pose.rotation.T @ (np.array(target[:3]) - pose.translation)
    angular = pin.log3(pose.rotation.T @ target_rotation)
    error = np.r_[linear, ANGULAR_LENGTH_M * angular]
    jac = model.frame_jacobian(seed)
    jac[3:] *= ANGULAR_LENGTH_M
    # Bound successive targets AND avoid integrating a growing lead on a lagging
    # joint. If feedback is already further away, allow hold or inward steps.
    lead = MAX_TRACKING_LEAD_RAD
    lo = np.maximum.reduce(
        [np.asarray(limits.minimum) - q, np.full(6, -STEP_RAD), np.minimum(0.0, actual - lead - q)]
    )
    hi = np.minimum.reduce(
        [np.asarray(limits.maximum) - q, np.full(6, STEP_RAD), np.maximum(0.0, actual + lead - q)]
    )
    if not np.all(np.isfinite(error)) or not np.all(np.isfinite(jac)):
        raise MotionError("nonfinite tracking IK linearization")
    # Prefer the full pose when a local inverse can attain it in this very
    # packet. Discard a singular / distant solution instead of clipping it
    # into an unrelated joint configuration.
    exact = np.linalg.lstsq(jac, error, rcond=1e-5)[0]
    if np.all(exact >= lo) and np.all(exact <= hi):
        command = limits.clip((q + exact).tolist(), "tracking IK target")
        candidate = result(command, "local_pose_step")
        if candidate.converged:
            check_cancelled()
            return candidate
    delta = _box_step(np, jac, error, lo, hi)
    initial_cost = math.hypot(
        previous.position_error_m, ANGULAR_LENGTH_M * previous.rotation_error_rad
    )
    for scale in (1.0, 0.5, 0.25, 0.125):
        check_cancelled()
        command = limits.clip((q + scale * delta).tolist(), "tracking IK target")
        if command == seed:
            break
        candidate = result(command, "bounded_tracking_step")
        cost = math.hypot(
            candidate.position_error_m, ANGULAR_LENGTH_M * candidate.rotation_error_rad
        )
        if cost < initial_cost:
            return candidate
    return previous
