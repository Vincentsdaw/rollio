"""Latest-target cache for continuous callers, without an extra smoothing filter.

No IPC/CAN ownership. The producer returns one update or None each tick;
None reuses the last accepted target, following Nero's runtime convention.
"""

import math
from dataclasses import dataclass

from .motion import MotionError


@dataclass(frozen=True, slots=True)
class JointTarget:
    positions_rad: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class PoseTarget:
    pose7: tuple[float, ...]


class TargetCache:
    """Single control-thread cache; invalid updates preserve the accepted goal.

    Goals use device limits. The controller bounds each outgoing increment;
    fresh pose messages advance a bounded TCP step; a missing message holds.
    """

    def __init__(self, limits, measured, *, model=None):
        self.limits = limits
        self.model = model
        self.goal = limits.clip(tuple(measured), "initial hold target")
        self.last_ik = None
        self.initial = self.goal
        self.accepted_updates = 0
        self.last_request = None
        self.last_accepted_measured = None
        self.last_accepted_seed = None
        self.rejected_updates = 0
        self.partial_updates = 0
        self.last_warning = None

    def offer(self, update, measured, *, cancelled=None):
        """Validate before assignment; the caller decides how to log rejection."""
        if update is None:
            return
        seed = self.goal
        try:
            ik = None
            if isinstance(update, JointTarget):
                candidate = self.limits.clip(update.positions_rad)
            elif isinstance(update, PoseTarget):
                if self.model is None:
                    raise MotionError("PoseTarget requires a kinematics model")
                from .tracking_ik import track_pose

                ik = track_pose(
                    self.model,
                    update.pose7,
                    limits=self.limits,
                    measured=measured,
                    q0=seed,
                    cancelled=cancelled,
                )
                candidate = ik.positions_rad
            else:
                raise MotionError("target source must return JointTarget, PoseTarget or None")
        except (TypeError, ValueError, RuntimeError) as exc:
            self.rejected_updates += 1
            self.last_warning = str(exc)
            raise
        self.goal = candidate
        self.accepted_updates += 1
        self.last_request = update
        self.last_accepted_measured = tuple(measured)
        self.last_accepted_seed = seed if ik is not None else None
        self.last_ik = ik
        self.last_warning = None
        if ik is not None and not ik.converged:
            self.partial_updates += 1
            self.last_warning = (
                f"TCP tracking: {ik.reason}; encoded target residual "
                f"{1000 * ik.position_error_m:.2f} mm, "
                f"{math.degrees(ik.rotation_error_rad):.2f} deg"
            )

    def describe(self):
        """Application-side acceptance and model diagnostics, never CAN ACK."""
        request = self.last_request
        return {
            "accepted_updates": self.accepted_updates,
            "rejected_updates": self.rejected_updates,
            "partial_updates": self.partial_updates,
            "initial_rad": self.initial,
            "goal_rad": self.goal,
            "last_target_kind": "end_pose"
            if isinstance(request, PoseTarget)
            else "joint_position"
            if isinstance(request, JointTarget)
            else None,
            "last_requested_pose7": request.pose7 if isinstance(request, PoseTarget) else None,
            "measured_at_acceptance_rad": self.last_accepted_measured,
            "ik_seed_rad": self.last_accepted_seed if self.last_ik is not None else None,
            "last_ik": self.last_ik.describe() if self.last_ik is not None else None,
            "last_warning": self.last_warning,
            "acceptance_scope": "host target cache only; no firmware/arrival acknowledgement",
        }
