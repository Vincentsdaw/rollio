"""Pure-NumPy ARX RTC core: action-clock scheduling, LatencyBudget, and bounded C2 continuation."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from math import factorial
import math
import numpy as np


# Hardware joint limits from PiPER device-info-left/right.json and measured 0.10 m gripper stroke.
PIPER_ARM_MIN = np.array([-2.6179939, 0.0, -2.9670597, -1.7453293, -1.2217305, -2.9670597], dtype=np.float64)
PIPER_ARM_MAX = np.array([2.6179939, 3.1415927, 0.0, 1.7453293, 1.2217305, 2.9670597], dtype=np.float64)
PIPER_ARM_INDICES = (0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12)
PIPER_GRIPPER_INDICES = (6, 13)
PIPER_ACTION_DIM = 14


def default_piper_bounds(
    action_dim: int = PIPER_ACTION_DIM,
    arm_indices: tuple[int, ...] = PIPER_ARM_INDICES,
    gripper_indices: tuple[int, ...] = PIPER_GRIPPER_INDICES,
    gripper_max_m: float = 0.10,
) -> tuple[np.ndarray, np.ndarray]:
    """Return lower and upper position bounds for dual-PiPER (14d) or single-arm (7d) vectors."""
    low = np.empty((action_dim,), dtype=np.float64)
    high = np.empty((action_dim,), dtype=np.float64)
    for idx_pos, dim_idx in enumerate(arm_indices):
        j = idx_pos % 6
        low[dim_idx] = PIPER_ARM_MIN[j]
        high[dim_idx] = PIPER_ARM_MAX[j]
    for dim_idx in gripper_indices:
        low[dim_idx] = 0.0
        high[dim_idx] = float(gripper_max_m)
    return low, high


def vector(value, size: int, name: str) -> np.ndarray:
    result = np.array(value, dtype=np.float64, copy=True)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f"{name} must be finite [{size}], got {result.shape}")
    return result


def check_positions(values, low: np.ndarray, high: np.ndarray) -> None:
    arr = np.asarray(values, dtype=np.float64)
    if arr.ndim < 1 or arr.shape[-1] != len(low):
        raise ValueError(f"State/action must end in {len(low)} dimensions, got {arr.shape}")
    bad = ~np.isfinite(arr) | (arr < low - 1e-7) | (arr > high + 1e-7)
    if bad.any():
        index = tuple(int(i) for i in np.argwhere(bad)[0])
        dim = index[-1]
        raise ValueError(
            f"State/action outside bounds at index={index}, dim={dim}: "
            f"value={arr[index]:.9g}, allowed=[{low[dim]:.9g}, {high[dim]:.9g}]"
        )


def clip_policy_actions(
    actions: np.ndarray, low: np.ndarray, high: np.ndarray, *, corrections: list[dict] | None = None
) -> np.ndarray:
    """Clamp finite policy actions to hardware bounds, optionally recording edits."""
    arr = np.array(actions, dtype=np.float64, copy=True)
    if not np.isfinite(arr).all():
        check_positions(arr, low, high)
    clipped = np.clip(arr, low, high)
    if corrections is not None:
        diff_mask = clipped != arr
        for step_idx, dim_idx in np.argwhere(diff_mask):
            corrections.append(
                {
                    "step_index": int(step_idx),
                    "dim": int(dim_idx),
                    "original": float(arr[step_idx, dim_idx]),
                    "corrected": float(clipped[step_idx, dim_idx]),
                }
            )
    return clipped


class PPoly:
    """Lightweight pure-NumPy piecewise polynomial matching scipy.interpolate.PPoly."""

    def __init__(self, c: np.ndarray, x: np.ndarray) -> None:
        self.c = np.asarray(c, dtype=np.float64)
        self.x = np.asarray(x, dtype=np.float64)
        if self.x.ndim != 1 or len(self.x) < 2 or self.c.shape[1] != len(self.x) - 1:
            raise ValueError(f"Invalid PPoly shapes: c={self.c.shape}, x={self.x.shape}")

    def derivative(self, nu: int = 1) -> PPoly:
        if nu == 0:
            return self
        if nu < 0:
            raise ValueError("Negative derivative order is not supported")
        order = self.c.shape[0]
        if nu >= order:
            zeros = np.zeros((1, self.c.shape[1], *self.c.shape[2:]), dtype=np.float64)
            return PPoly(zeros, self.x)
        coeffs = self.c
        for _ in range(nu):
            deg = coeffs.shape[0] - 1
            powers = np.arange(deg, 0, -1, dtype=np.float64).reshape((-1,) + (1,) * (coeffs.ndim - 1))
            coeffs = coeffs[:-1] * powers
        return PPoly(coeffs, self.x)

    def __call__(self, t, nu: int = 0) -> np.ndarray:
        if nu != 0:
            return self.derivative(nu)(t)
        t_arr = np.asarray(t, dtype=np.float64)
        scalar = t_arr.ndim == 0
        t_1d = np.atleast_1d(t_arr)
        m = len(self.x) - 1
        idx = np.clip(np.searchsorted(self.x, t_1d, side="right") - 1, 0, m - 1)
        u = t_1d - self.x[idx]
        # Broadcast u over trailing dimensions of c: (K, len(t), *D).
        expand = (slice(None),) + (None,) * (self.c.ndim - 2)
        u_exp = u[(slice(None),) + (None,) * (self.c.ndim - 2)]
        out = self.c[0, idx].copy()
        for k in range(1, self.c.shape[0]):
            out = out * u_exp + self.c[k, idx]
        return out[0] if scalar else out


def _pchip_slopes(times: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Compute shape-preserving PCHIP slopes matching scipy.interpolate.PchipInterpolator."""
    hk = np.diff(times)
    mk = np.diff(points, axis=0) / hk[:, None]
    n_knots, n_dims = points.shape
    slopes = np.zeros((n_knots, n_dims), dtype=np.float64)
    if n_knots == 2:
        slopes[0] = mk[0]
        slopes[1] = mk[0]
        return slopes

    same_sign = (mk[:-1] * mk[1:]) > 0.0
    w1 = (2.0 * hk[1:] + hk[:-1])[:, None]
    w2 = (hk[1:] + 2.0 * hk[:-1])[:, None]
    with np.errstate(divide="ignore", invalid="ignore"):
        harmonic = (w1 + w2) / (w1 / mk[:-1] + w2 / mk[1:])
    slopes[1:-1] = np.where(same_sign, harmonic, 0.0)

    def edge_slope(h0: float, h1: float, m0: np.ndarray, m1: np.ndarray) -> np.ndarray:
        d = ((2.0 * h0 + h1) * m0 - h0 * m1) / (h0 + h1)
        mask_zero = (np.sign(d) != np.sign(m0)) | (m0 == 0.0)
        d = np.where(mask_zero, 0.0, d)
        mask_cap = (np.sign(m0) != np.sign(m1)) & (np.abs(d) > np.abs(3.0 * m0))
        return np.where(mask_cap, 3.0 * m0, d)

    slopes[0] = edge_slope(float(hk[0]), float(hk[1]), mk[0], mk[1])
    slopes[-1] = edge_slope(float(hk[-1]), float(hk[-2]), mk[-1], mk[-2])
    return slopes


def _pchip_curvature(times: np.ndarray, points: np.ndarray, slopes: np.ndarray) -> np.ndarray:
    """Compute averaged left/right cubic Hermite curvatures at interior PCHIP knots."""
    hk = np.diff(times)[:, None]
    mk = np.diff(points, axis=0) / hk
    s0, s1 = slopes[:-1], slopes[1:]
    c2_right = (6.0 * mk - 4.0 * s0 - 2.0 * s1) / hk
    c2_left = (-6.0 * mk + 2.0 * s0 + 4.0 * s1) / hk
    curvature = np.empty_like(points)
    curvature[0] = c2_right[0]
    curvature[-1] = c2_left[-1]
    if len(points) > 2:
        curvature[1:-1] = 0.5 * (c2_right[1:] + c2_left[:-1])
    return curvature


def quintic(times: np.ndarray, points: np.ndarray, velocity: np.ndarray, acceleration: np.ndarray) -> PPoly:
    """Build a C2 quintic piecewise polynomial from knot values, velocities, and accelerations."""
    dt = np.diff(times)[:, None]
    delta = np.diff(points, axis=0)
    v0, v1 = velocity[:-1] * dt, velocity[1:] * dt
    a0, a1 = acceleration[:-1] * dt**2, acceleration[1:] * dt**2
    coefficients = [
        points[:-1],
        v0,
        a0 / 2.0,
        10.0 * delta - 6.0 * v0 - 4.0 * v1 - 1.5 * a0 + 0.5 * a1,
        -15.0 * delta + 8.0 * v0 + 7.0 * v1 + 1.5 * a0 - a1,
        6.0 * delta - 3.0 * v0 - 3.0 * v1 - 0.5 * a0 + 0.5 * a1,
    ]
    scaled = np.stack([coefficients[k] / dt**k for k in range(5, -1, -1)])
    return PPoly(scaled, times)


def _quadratic_roots_masked(a: np.ndarray, b: np.ndarray, c: np.ndarray, dt: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return two candidate root arrays and validity masks inside (0, dt)."""
    scale = np.maximum.reduce([np.abs(a) * dt**2, np.abs(b) * dt, np.abs(c), np.ones_like(c)])
    is_quad = np.abs(a) > 1e-13 * scale / np.maximum(dt**2, 1e-12)
    is_lin = (~is_quad) & (np.abs(b) > 1e-13 * scale / np.maximum(dt, 1e-12))

    r1 = np.zeros_like(c)
    r2 = np.zeros_like(c)
    m1 = np.zeros(c.shape, dtype=bool)
    m2 = np.zeros(c.shape, dtype=bool)

    if np.any(is_lin):
        lin_r = np.zeros_like(c)
        with np.errstate(divide="ignore", invalid="ignore"):
            lin_r[is_lin] = -c[is_lin] / b[is_lin]
        valid = is_lin & np.isfinite(lin_r) & (lin_r > 0.0) & (lin_r < dt)
        r1 = np.where(valid, lin_r, r1)
        m1 |= valid

    if np.any(is_quad):
        disc = b * b - 4.0 * a * c
        has_real = is_quad & (disc >= 0.0)
        sqrt_disc = np.sqrt(np.maximum(disc, 0.0))
        with np.errstate(divide="ignore", invalid="ignore"):
            q1 = (-b + sqrt_disc) / (2.0 * a)
            q2 = (-b - sqrt_disc) / (2.0 * a)
        v1 = has_real & np.isfinite(q1) & (q1 > 0.0) & (q1 < dt)
        v2 = has_real & np.isfinite(q2) & (q2 > 0.0) & (q2 < dt)
        r1 = np.where(v1, q1, r1)
        m1 |= v1
        r2 = np.where(v2, q2, r2)
        m2 |= v2
    return np.stack([r1, r2], axis=0), np.stack([m1, m2], axis=0)


def _cubic_roots_masked(
    a: np.ndarray, b: np.ndarray, c: np.ndarray, d: np.ndarray, dt: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Return 3 candidate root arrays and validity masks inside (0, dt) for a*u^3 + b*u^2 + c*u + d = 0."""
    scale = np.maximum.reduce(
        [np.abs(a) * dt**3, np.abs(b) * dt**2, np.abs(c) * dt, np.abs(d), np.ones_like(d)]
    )
    is_cubic = np.abs(a) > 1e-13 * scale / np.maximum(dt**3, 1e-18)

    roots = np.zeros((3, *d.shape), dtype=np.float64)
    masks = np.zeros((3, *d.shape), dtype=bool)

    if np.any(~is_cubic):
        qr, qm = _quadratic_roots_masked(b, c, d, dt)
        roots[:2] = np.where(~is_cubic[None, ...], qr, roots[:2])
        masks[:2] = np.where(~is_cubic[None, ...], qm, masks[:2])

    if np.any(is_cubic):
        safe_a = np.where(is_cubic, a, 1.0)
        bb = b / safe_a
        cc = c / safe_a
        dd = d / safe_a
        shift = bb / 3.0
        p = cc - bb * bb / 3.0
        q = (2.0 * bb * bb * bb) / 27.0 - (bb * cc) / 3.0 + dd
        disc = (q * 0.5) ** 2 + (p / 3.0) ** 3

        # 1 real root (or double/triple root at disc >= 0)
        single = is_cubic & (disc >= -1e-18)
        if np.any(single):
            sqrt_d = np.sqrt(np.maximum(disc, 0.0))
            u_single = np.cbrt(-0.5 * q + sqrt_d) + np.cbrt(-0.5 * q - sqrt_d) - shift
            valid = single & np.isfinite(u_single) & (u_single > 0.0) & (u_single < dt)
            roots[0] = np.where(valid, u_single, roots[0])
            masks[0] |= valid

        # 3 distinct real roots (casus irreducibilis: disc < 0 and p < 0)
        triple = is_cubic & (disc < -1e-18) & (p < 0.0)
        if np.any(triple):
            safe_p = np.where(triple, p, -1.0)
            amp = 2.0 * np.sqrt(-safe_p / 3.0)
            arg = (3.0 * q / (2.0 * safe_p)) * np.sqrt(-3.0 / safe_p)
            phi = np.arccos(np.clip(arg, -1.0, 1.0))
            for k in range(3):
                uk = amp * np.cos((phi - 2.0 * np.pi * k) / 3.0) - shift
                valid_k = triple & np.isfinite(uk) & (uk > 0.0) & (uk < dt)
                roots[k] = np.where(valid_k, uk, roots[k])
                masks[k] |= valid_k
    return roots, masks


def _eval_local(coeffs: np.ndarray, u: np.ndarray) -> np.ndarray:
    """Evaluate polynomial coefficients (K, M, D) at local offsets u (..., M, D or 1)."""
    shape = np.broadcast_shapes(coeffs[0].shape, u.shape)
    out = np.broadcast_to(coeffs[0], shape).copy()
    for k in range(1, coeffs.shape[0]):
        out = out * u + coeffs[k]
    return out


def component_peaks(spline: PPoly, order: int) -> np.ndarray:
    """Exact derivative extrema |d^order/dt^order spline| per segment and dimension."""
    if order not in (1, 2):
        raise ValueError(f"component_peaks supports order 1 or 2, got {order}")
    deriv = spline.derivative(order)
    dt = np.diff(deriv.x)[:, None]
    c = deriv.c  # shape: (5, M, D) for order=1, (4, M, D) for order=2
    at_left = np.abs(c[-1])
    at_right = np.abs(_eval_local(c, dt))
    result = np.maximum(at_left, at_right)

    dd = deriv.derivative()
    if order == 2:
        roots, masks = _quadratic_roots_masked(dd.c[0], dd.c[1], dd.c[2], dt)
    else:
        roots, masks = _cubic_roots_masked(dd.c[0], dd.c[1], dd.c[2], dd.c[3], dt)
    vals = np.abs(_eval_local(c, roots))
    vals = np.where(masks, vals, 0.0)
    return np.maximum(result, vals.max(axis=0))


def _quartic_interior_extrema(spline: PPoly) -> tuple[np.ndarray, np.ndarray]:
    """Return exact interior min and max of a degree-<=5 PPoly per dimension via companion eigenvalues."""
    c = spline.c
    dt = np.diff(spline.x)
    m, d = c.shape[1], c.shape[2]
    low = np.minimum(c[-1].min(axis=0), _eval_local(c, dt[:, None]).min(axis=0))
    high = np.maximum(c[-1].max(axis=0), _eval_local(c, dt[:, None]).max(axis=0))

    deriv = spline.derivative(1)
    dc = deriv.c  # (5, M, D) -> degree 4
    deg = dc.shape[0] - 1
    if deg < 1:
        return low, high
    lead = dc[0]
    scale = np.max(np.abs(dc), axis=0)
    nondeg = np.abs(lead) > 1e-13 * np.maximum(scale, 1.0)

    # Handle non-degenerate quartics with batched companion matrix eigenvalues,
    # and degenerate segments with exact cubic roots.
    if np.any(nondeg):
        rows = np.argwhere(nondeg)
        count = len(rows)
        comp = np.zeros((count, deg, deg), dtype=np.float64)
        if deg > 1:
            comp[:, 1:, :-1] = np.eye(deg - 1, dtype=np.float64)
        seg_idx = rows[:, 0]
        dim_idx = rows[:, 1]
        comp[:, 0, :] = -dc[1:, seg_idx, dim_idx].T / lead[seg_idx, dim_idx][:, None]
        eigs = np.linalg.eigvals(comp)  # (count, deg)
        real_mask = (np.abs(eigs.imag) < 1e-8)
        u_real = eigs.real
        dt_rows = dt[seg_idx][:, None]
        valid = real_mask & np.isfinite(u_real) & (u_real > 0.0) & (u_real < dt_rows)
        if np.any(valid):
            v_idx, r_idx = np.nonzero(valid)
            s_i = seg_idx[v_idx]
            d_i = dim_idx[v_idx]
            u_i = u_real[v_idx, r_idx]
            vals = c[0, s_i, d_i].copy()
            for k in range(1, c.shape[0]):
                vals = vals * u_i + c[k, s_i, d_i]
            np.minimum.at(low, d_i, vals)
            np.maximum.at(high, d_i, vals)

    if np.any(~nondeg) and dc.shape[0] >= 4:
        sub = dc[-4:]
        roots, masks = _cubic_roots_masked(sub[0], sub[1], sub[2], sub[3], dt[:, None])
        masks = masks & (~nondeg)[None, ...]
        if np.any(masks):
            vals = _eval_local(c, roots)
            low = np.minimum(low, np.where(masks, vals, np.inf).min(axis=(0, 1)))
            high = np.maximum(high, np.where(masks, vals, -np.inf).max(axis=(0, 1)))

    return low, high


def scalar_range(spline: PPoly) -> tuple[float, float]:
    """Exact scalar position range of a 1D PPoly, including interior stationary points."""
    low, high = _quartic_interior_extrema(spline)
    return float(low[0]), float(high[0])


class IncompatibleContinuation(ValueError):
    """Raised when an RTC reply is incompatible with the old overlap or cannot be planned."""


class ContinuationPlanningError(IncompatibleContinuation):
    """Raised when bounded C2 trajectory timing diverges or overshoots limits."""


def axis_brake(
    position: float,
    velocity: float,
    acceleration: float,
    speed_limit: float,
    acceleration_limit: float,
    low: float,
    high: float,
) -> tuple[float, float]:
    """Find a bounded C2 stop without changing the committed initial derivatives."""
    if abs(velocity) < 1e-12 and abs(acceleration) < 1e-12:
        return 0.0, float(position)
    upper = max(2.0, 4.0 * abs(velocity) / acceleration_limit)
    for duration in np.geomspace(0.001, upper, 120):
        endpoint = position + velocity * duration / 2.0 + acceleration * duration**2 / 12.0
        curve = quintic(
            np.array([0.0, duration]),
            np.array([[position], [endpoint]]),
            np.array([[velocity], [0.0]]),
            np.array([[acceleration], [0.0]]),
        )
        if (
            component_peaks(curve, 1).max() <= speed_limit + 1e-7
            and component_peaks(curve, 2).max() <= acceleration_limit + 1e-7
        ):
            curve_low, curve_high = scalar_range(curve)
            if curve_low >= low - 1e-7 and curve_high <= high + 1e-7:
                return float(duration), float(endpoint)
    raise ContinuationPlanningError("No bounded axis braking transition; keep old stopping trajectory")


def gripper_brake(
    position: float,
    velocity: float,
    acceleration: float,
    speed_limit: float,
    acceleration_limit: float,
    max_width: float,
) -> tuple[float, float]:
    return axis_brake(position, velocity, acceleration, speed_limit, acceleration_limit, low=0.0, high=max_width)


def merge_axis_curves(
    base_curve: PPoly,
    gripper_curves: dict[int, PPoly],
) -> PPoly:
    """Merge independent C2 axis splines into a unified multi-axis PPoly."""
    axis_curves = gripper_curves  # Preserve the keyword accepted by merge_gripper_curves.
    all_times = [base_curve.x] + [curve.x for curve in axis_curves.values()]
    times = np.unique(np.concatenate(all_times))
    t_left = times[:-1]
    coefficients = []
    for k in range(5, -1, -1):
        block = base_curve(t_left, k).copy()
        for dim_idx, curve in axis_curves.items():
            block[:, dim_idx] = curve(t_left, k)[:, 0]
        coefficients.append(block / factorial(k))
    return PPoly(np.stack(coefficients), times)


merge_gripper_curves = merge_axis_curves


def reference_derivatives(plan, elapsed: float) -> tuple[np.ndarray, np.ndarray]:
    """Return velocity and acceleration vectors on a Continuation or CommittedContinuation."""
    return plan.derivatives(elapsed)


class Continuation:
    """Bounded C2 quintic trajectory over arm joints + grippers (matching ARX Continuation)."""

    def __init__(
        self,
        anchor: np.ndarray,
        initial_velocity: np.ndarray,
        actions: np.ndarray,
        policy_hz: float = 30.0,
        velocity: float = 1.35,
        acceleration: float = 4.5,
        gripper_speed: float = 0.25,
        *,
        bounds: tuple[np.ndarray, np.ndarray] | None = None,
        intervals: np.ndarray | None = None,
        initial_acceleration: np.ndarray | None = None,
        arm_indices: tuple[int, ...] = PIPER_ARM_INDICES,
        gripper_indices: tuple[int, ...] = PIPER_GRIPPER_INDICES,
        gripper_acceleration: float | None = None,
        timing: str = "local",
        bounded_gripper: bool = True,
        retime_relaxation: float = 1.0,
    ) -> None:
        if not 0 < retime_relaxation <= 1:
            raise ValueError("retime_relaxation must be in (0, 1]")
        action_dim = len(arm_indices) + len(gripper_indices)
        self.arm_indices = tuple(arm_indices)
        self.gripper_indices = tuple(gripper_indices)
        self.anchor = vector(anchor, action_dim, "continuation anchor")
        vstart = vector(initial_velocity, action_dim, "initial reference velocity")
        astart = (
            np.zeros(action_dim, dtype=np.float64)
            if initial_acceleration is None
            else vector(initial_acceleration, action_dim, "initial reference acceleration")
        )
        grip_accel = gripper_speed * policy_hz / 10.0 if gripper_acceleration is None else float(gripper_acceleration)
        if any(
            not math.isfinite(val) or val <= 0.0
            for val in (policy_hz, velocity, acceleration, gripper_speed, grip_accel)
        ):
            raise ValueError("Invalid continuation rate or kinematic limit")
        if timing not in ("local", "global"):
            raise ValueError("Trajectory timing must be local or global")

        vlimits = np.empty((action_dim,), dtype=np.float64)
        alimits = np.empty((action_dim,), dtype=np.float64)
        for idx in self.arm_indices:
            vlimits[idx] = float(velocity)
            alimits[idx] = float(acceleration)
        for idx in self.gripper_indices:
            vlimits[idx] = float(gripper_speed)
            alimits[idx] = grip_accel

        self.actions = np.array(actions, dtype=np.float64, copy=True)
        if self.actions.ndim != 2 or self.actions.shape[1] != action_dim or len(self.actions) == 0:
            raise ValueError(f"Continuation needs nonempty [N, {action_dim}] actions")
        if not np.isfinite(self.actions).all() or not np.isfinite(vstart).all() or not np.isfinite(astart).all():
            raise ValueError("Non-finite continuation actions or boundary derivatives")
        if np.any(np.abs(vstart) > vlimits + 1e-7) or np.any(np.abs(astart) > alimits + 1e-6):
            raise ValueError("Initial reference velocity/acceleration exceeds continuation limit")

        points = np.vstack([self.anchor, self.actions])
        if bounds is not None:
            low, high = np.asarray(bounds[0], dtype=np.float64), np.asarray(bounds[1], dtype=np.float64)
            check_positions(points, low, high)
        else:
            low = high = None

        dt = (
            np.full(len(self.actions), 1.0 / policy_hz, dtype=np.float64)
            if intervals is None
            else np.array(intervals, dtype=np.float64, copy=True)
        )
        if dt.shape != (len(self.actions),) or not np.isfinite(dt).all() or np.any(dt <= 0.0):
            raise ValueError("Continuation intervals must be finite positive [N]")

        self.requested_intervals = dt.copy()
        self.gripper_repaired = False
        brakes: dict[int, tuple[float, float]] = {}

        for iteration in range(200):
            times = np.r_[0.0, np.cumsum(dt)]
            if (
                not np.isfinite(times).all()
                or np.any(np.diff(times) <= 0.0)
                or times[-1] > 1000.0 * self.requested_intervals.sum()
            ):
                raise ContinuationPlanningError(
                    f"C2 retiming diverged with fixed boundary derivatives (iteration={iteration}, duration_s={times[-1]:.6g})"
                )

            slopes = _pchip_slopes(times, points)
            curvature = _pchip_curvature(times, points, slopes)
            curvature[np.abs(slopes) < 1e-12] = 0.0
            curvature = np.clip(curvature, -alimits, alimits)
            slopes[0], slopes[-1] = vstart, 0.0
            curvature[0], curvature[-1] = astart, 0.0
            spline = quintic(times, points, slopes, curvature)

            if brakes:
                axis_curves = {}
                for dim_idx, (brake_time, brake_pos) in brakes.items():
                    if brake_time > 0.0:
                        axis_times = np.r_[0.0, brake_time, times[1:]]
                        axis_points = np.r_[points[0, dim_idx], brake_pos, points[1:, dim_idx]]
                    else:
                        axis_times = times
                        axis_points = points[:, dim_idx]
                    axis_vel = np.zeros((len(axis_times), 1), dtype=np.float64)
                    axis_acc = np.zeros_like(axis_vel)
                    axis_vel[0, 0] = vstart[dim_idx]
                    axis_acc[0, 0] = astart[dim_idx]
                    axis_curves[dim_idx] = quintic(axis_times, axis_points[:, None], axis_vel, axis_acc)
                spline = merge_axis_curves(spline, axis_curves)

            speed = component_peaks(spline, 1)
            accel = component_peaks(spline, 2)
            if brakes:
                interval = np.searchsorted(times, spline.x[:-1], side="right") - 1
                speed_by_action = np.zeros((len(dt), action_dim), dtype=np.float64)
                accel_by_action = np.zeros((len(dt), action_dim), dtype=np.float64)
                np.maximum.at(speed_by_action, interval, speed)
                np.maximum.at(accel_by_action, interval, accel)
                speed, accel = speed_by_action, accel_by_action

            factor = np.maximum(
                1.0,
                np.maximum((speed / vlimits).max(axis=1), np.sqrt(accel / alimits).max(axis=1)),
            )
            if factor.max() <= 1.0 + 1e-7:
                if low is not None and high is not None:
                    ext_low, ext_high = _quartic_interior_extrema(spline)
                    added_brake = False
                    for dim_idx in np.flatnonzero((ext_low < low - 1e-7) | (ext_high > high + 1e-7)):
                        is_gripper = dim_idx in self.gripper_indices
                        if dim_idx in brakes or (is_gripper and not bounded_gripper):
                            continue
                        brake_time, brake_pos = axis_brake(
                            float(points[0, dim_idx]),
                            float(vstart[dim_idx]),
                            float(astart[dim_idx]),
                            float(vlimits[dim_idx]),
                            float(alimits[dim_idx]),
                            float(low[dim_idx]),
                            float(high[dim_idx]),
                        )
                        brakes[int(dim_idx)] = (brake_time, brake_pos)
                        delta = np.abs(np.diff(np.r_[brake_pos, points[1:, dim_idx]]))
                        required = np.maximum(
                            1.875 * delta / vlimits[dim_idx],
                            np.sqrt((10.0 / math.sqrt(3.0)) * delta / alimits[dim_idx]),
                        ) * 1.01
                        if brake_time > 0.0:
                            required[0] = max(required[0] + brake_time, brake_time + 1e-3)
                        dt = np.maximum(dt, required)
                        if is_gripper:
                            self.gripper_repaired = True
                        added_brake = True
                    if added_brake:
                        continue
                break

            if timing == "global":
                factor[:] = factor.max()
            # Neighbouring intervals share derivatives. Grow violating intervals
            # incrementally and recheck the same peaks on every new spline.
            grow = factor > 1.0 + 1e-7
            if retime_relaxation != 1.0:
                factor = 1.0 + retime_relaxation * (factor - 1.0)
            dt *= np.where(grow, factor * 1.01, 1.0)
        else:
            raise ContinuationPlanningError("No bounded C2 continuation found within 200 iterations")

        if low is not None and high is not None:
            ext_low, ext_high = _quartic_interior_extrema(spline)
            bad_low = ext_low < low - 1e-7
            bad_high = ext_high > high + 1e-7
            if np.any(bad_low) or np.any(bad_high):
                bad_dim = int(np.flatnonzero(bad_low | bad_high)[0])
                raise ContinuationPlanningError(f"Continuation spline overshoots axis {bad_dim + 1} limits")

        self.repaired_axes: tuple[int, ...] = tuple(sorted(brakes))
        self.reference_spline = spline
        self.times = times
        self.duration = float(times[-1])
        self.scale = self.duration / (len(self.actions) / policy_hz)
        self.locked_steps = 0
        self.locked_duration = 0.0
        self.initial_velocity = vstart
        self.initial_acceleration = astart
        self.gripper_acceleration = grip_accel

    def derivatives(self, elapsed: float) -> tuple[np.ndarray, np.ndarray]:
        if elapsed >= self.duration:
            z = np.zeros((self.actions.shape[1],), dtype=np.float64)
            return z, z.copy()
        stamp = float(np.clip(elapsed, 0.0, self.duration))
        return self.reference_spline(stamp, 1), self.reference_spline(stamp, 2)

    def sample(self, elapsed: float) -> np.ndarray:
        stamp = float(np.clip(elapsed, 0.0, self.duration))
        return self.reference_spline(stamp)


class CommittedContinuation:
    """Reuse the old physical reference over the committed locked prefix, then C2 tail."""

    def __init__(
        self,
        old: Continuation | CommittedContinuation,
        old_elapsed: float,
        actions: np.ndarray,
        locked_steps: int,
        intervals: np.ndarray,
        *,
        policy_hz: float = 30.0,
        velocity: float = 1.35,
        acceleration: float = 4.5,
        gripper_speed: float = 0.25,
        gripper_acceleration: float | None = None,
        bounds: tuple[np.ndarray, np.ndarray] | None = None,
        arm_indices: tuple[int, ...] = PIPER_ARM_INDICES,
        gripper_indices: tuple[int, ...] = PIPER_GRIPPER_INDICES,
        timing: str = "local",
        bounded_gripper: bool = True,
        retime_relaxation: float = 1.0,
    ) -> None:
        while isinstance(old, CommittedContinuation) and old_elapsed >= old.locked_duration:
            old_elapsed -= old.locked_duration
            old = old.tail
        self.actions = np.array(actions, dtype=np.float64, copy=True)
        self.anchor = old.sample(old_elapsed)
        self.old = old
        self.old_elapsed = float(old_elapsed)
        self.locked_steps = int(locked_steps)
        self.requested_intervals = np.array(intervals, dtype=np.float64, copy=True)
        self.locked_duration = float(np.sum(self.requested_intervals[: self.locked_steps]))
        boundary = self.old_elapsed + self.locked_duration
        tail_anchor = old.sample(boundary)
        v_boundary, a_boundary = reference_derivatives(old, boundary)
        self.tail = Continuation(
            tail_anchor,
            v_boundary,
            self.actions[self.locked_steps :],
            policy_hz=policy_hz,
            velocity=velocity,
            acceleration=acceleration,
            gripper_speed=gripper_speed,
            bounds=bounds,
            intervals=self.requested_intervals[self.locked_steps :],
            initial_acceleration=a_boundary,
            arm_indices=arm_indices,
            gripper_indices=gripper_indices,
            gripper_acceleration=gripper_acceleration,
            timing=timing,
            bounded_gripper=bounded_gripper,
            retime_relaxation=retime_relaxation,
        )
        self.gripper_repaired = self.tail.gripper_repaired
        self.repaired_axes: tuple[int, ...] = self.tail.repaired_axes
        self.times = np.r_[
            0.0,
            np.cumsum(self.requested_intervals[: self.locked_steps]),
            self.locked_duration + self.tail.times[1:],
        ]
        self.duration = float(self.times[-1])
        self.scale = self.duration / (len(self.actions) / policy_hz)
        self.initial_velocity, self.initial_acceleration = reference_derivatives(old, self.old_elapsed)
        self.gripper_acceleration = self.tail.gripper_acceleration

    def sample(self, elapsed: float) -> np.ndarray:
        if elapsed < self.locked_duration:
            return self.old.sample(self.old_elapsed + max(0.0, float(elapsed)))
        return self.tail.sample(float(elapsed) - self.locked_duration)

    def derivatives(self, elapsed: float) -> tuple[np.ndarray, np.ndarray]:
        if elapsed < self.locked_duration:
            return reference_derivatives(self.old, self.old_elapsed + max(0.0, float(elapsed)))
        return self.tail.derivatives(float(elapsed) - self.locked_duration)


def consumed_actions(plan: Continuation | CommittedContinuation, elapsed: float) -> int:
    """Count logical action intervals already passed on the reference clock."""
    return min(
        len(plan.actions),
        max(0, int(np.searchsorted(plan.times[1:], float(elapsed) + 1e-9, side="right"))),
    )


class LatencyBudget:
    """ARX paper delay queue: max of the last N actual consumed action delays."""

    def __init__(self, initial_steps: int, size: int = 10) -> None:
        if isinstance(initial_steps, bool) or int(initial_steps) != initial_steps or initial_steps < 0:
            raise ValueError("Initial delay must be a nonnegative integer action count")
        if size < 1:
            raise ValueError("Delay history size must be positive")
        self.samples: deque[int] = deque([int(initial_steps)], maxlen=int(size))

    def observe(self, steps: int) -> None:
        if isinstance(steps, bool) or not np.isfinite(steps) or steps < 0 or int(steps) != steps:
            raise ValueError("Observed delay must be a nonnegative integer action count")
        self.samples.append(int(steps))

    @property
    def estimate(self) -> int:
        return max(self.samples)


def initial_delay_from_warmup(rtts: list[float] | np.ndarray, policy_hz: float, preparation_s: float = 0.02) -> int:
    """Conservative nominal-period delay seed from post-compile warmup RTTs."""
    samples = np.asarray(rtts, dtype=np.float64)
    if samples.ndim != 1 or len(samples) == 0 or not np.isfinite(samples).all() or np.any(samples < 0.0):
        raise ValueError("Warmup RTTs must be finite nonnegative samples")
    if not math.isfinite(policy_hz) or policy_hz <= 0.0 or not math.isfinite(preparation_s) or preparation_s < 0.0:
        raise ValueError("Invalid policy_hz or preparation_s")
    periods = (float(samples.max()) + preparation_s) * policy_hz
    return int(np.ceil(np.nextafter(periods, -np.inf)))


def startup_prefix_steps(
    nominal_delay_steps: int, minimum_execution_steps: int, action_horizon: int
) -> int:
    """Select a protocol-legal startup hard prefix without changing nominal delay reporting."""
    for value in (nominal_delay_steps, minimum_execution_steps, action_horizon):
        if isinstance(value, bool) or not isinstance(value, (int, np.integer)):
            raise ValueError("Delay, trigger, and horizon must be integer step counts")
    if nominal_delay_steps < 0 or not 1 <= minimum_execution_steps < action_horizon:
        raise ValueError("Invalid startup delay or minimum execution steps")
    return int(min(nominal_delay_steps, action_horizon // 2, action_horizon - minimum_execution_steps))


def default_min_execution_steps(horizon: int) -> int:
    """Use H//2 for long chunks (H>=50 -> 25) and s_min=8 on H=30 to balance reactivity and overlap buffer."""
    return horizon // 2 if horizon >= 50 else max(1, min(horizon // 2, 8))


def compute_prefix_weights(delay: int, length: int, horizon: int, schedule: str = "exp") -> np.ndarray:
    """Compute official Physical Intelligence RTC soft-masking weights across [0, horizon)."""
    if horizon < 1 or length < 0 or delay < 0:
        raise ValueError(f"Invalid RTC dimensions: delay={delay}, length={length}, horizon={horizon}")
    start = min(delay, length)
    index = np.arange(horizon, dtype=np.float64)
    if schedule == "ones":
        weights = np.ones(horizon, dtype=np.float64)
    elif schedule == "zeros":
        weights = (index < start).astype(np.float64)
    elif schedule in ("linear", "exp"):
        denom = max(1.0, float(length - start + 1))
        linear = np.clip((length - index) / denom, 0.0, 1.0)
        weights = linear * np.expm1(linear) / np.expm1(1.0) if schedule == "exp" else linear
    else:
        raise ValueError(f"Unsupported RTC attention schedule: {schedule!r}")
    return np.where(index < length, weights, 0.0)


def check_compatibility(
    new_actions: np.ndarray,
    old_suffix: np.ndarray,
    check_idx: int,
    max_joint_error_rad: float,
    arm_indices: tuple[int, ...] = PIPER_ARM_INDICES,
) -> float | None:
    """Reject contradictory RTC predictions whose arm jump at handoff exceeds max_joint_error_rad."""
    if check_idx >= len(old_suffix):
        return None
    diff = np.asarray(new_actions[check_idx, arm_indices], dtype=np.float64) - np.asarray(
        old_suffix[check_idx, arm_indices], dtype=np.float64
    )
    error = float(np.max(np.abs(diff)))
    if error > max_joint_error_rad:
        worst_arm_idx = int(np.argmax(np.abs(diff)))
        raise IncompatibleContinuation(
            f"RTC overlap arm axis {worst_arm_idx} error={math.degrees(error):.2f}deg "
            f"exceeds limit={math.degrees(max_joint_error_rad):.2f}deg"
        )
    return error


def remaining_intervals(
    plan: Continuation | CommittedContinuation, elapsed: float, start_local_index: int, output_steps: int, policy_hz: float
) -> np.ndarray:
    """Compute exact remaining time intervals for [consumed..horizon) at handoff."""
    done = consumed_actions(plan, elapsed)
    used = done - start_local_index
    if used < 0 or used >= output_steps:
        raise IncompatibleContinuation("No usable suffix at the current action cursor")
    intervals = np.full(output_steps - used, 1.0 / policy_hz, dtype=np.float64)
    overlap = np.diff(np.r_[elapsed, plan.times[done + 1 :]])
    if len(overlap) > len(intervals):
        raise IncompatibleContinuation("Overlap intervals exceed remaining output steps")
    intervals[: len(overlap)] = overlap
    return intervals
