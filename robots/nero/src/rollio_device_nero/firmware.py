"""Shared pyAgxArm firmware selection for the Rollio Nero driver."""

from __future__ import annotations

from typing import Any

NERO_FIRMWARE_PROFILE = "v120"


def create_nero_arm_config(pyagxarm: Any, interface: str) -> Any:
    """Build a pyAgxArm config for Nero controller firmware 1.20 or later."""
    firmware = getattr(pyagxarm.NeroFW, "V120", None)
    if firmware is None:
        raise RuntimeError(
            "installed pyAgxArm does not provide NeroFW.V120; install the "
            "version pinned by robots/nero/pyproject.toml"
        )
    return pyagxarm.create_agx_arm_config(
        robot=pyagxarm.ArmModel.NERO,
        firmeware_version=firmware,
        channel=interface,
    )


__all__ = ["NERO_FIRMWARE_PROFILE", "create_nero_arm_config"]
