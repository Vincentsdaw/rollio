"""Concrete controllers over the shared backend; JS is the selected default."""

import time
from collections.abc import Callable
from typing import cast

from .. import DEFAULT_ARM_COMMAND_FREQUENCY_HZ, DEFAULT_ARM_CONTROLLER
from ..arm import ArmBackend, ArmController, JSBackend, MoveJBackend
from ..backend import joint_mode_parameters
from ..motion import MotionError
from .js import JSController
from .mit import MIT_NOT_IMPLEMENTED, MITController
from .move_j import MoveJController

__all__ = ["JSController", "MITController", "MoveJController", "create_arm_controller"]


def describe_controller(mode: str) -> dict:
    """Pure preview/trace metadata. Standard status does not report the flag."""
    if mode == "mit":
        raise MotionError(MIT_NOT_IMPLEMENTED)
    if mode not in ("move_j", "js"):
        raise MotionError(f"unsupported arm controller: {mode!r}")
    return {
        "controller": mode,
        "requested_mode_parameters": joint_mode_parameters(mode),
        "mode_flag_feedback_verified": False,
        "mode_feedback_scope": "CAN/MOVE J status only; is_mit_mode is not reported",
    }


def create_arm_controller(
    backend: ArmBackend,
    *,
    mode: str = DEFAULT_ARM_CONTROLLER,
    clock: Callable[[], float] = time.monotonic,
    frequency_hz: float = DEFAULT_ARM_COMMAND_FREQUENCY_HZ,
) -> ArmController:
    """Choose an implementation without opening CAN or issuing motor commands."""
    describe_controller(mode)
    if mode == "move_j":
        return MoveJController(cast(MoveJBackend, backend), clock=clock, frequency_hz=frequency_hz)
    return JSController(cast(JSBackend, backend), clock=clock, frequency_hz=frequency_hz)
