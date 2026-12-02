"""Firmware-profile tests that do not open a CAN interface."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from rollio_device_nero.firmware import NERO_FIRMWARE_PROFILE, create_nero_arm_config


def fake_sdk(*, with_v120: bool = True):
    nero_fw = SimpleNamespace(V120="v120") if with_v120 else SimpleNamespace(V112="v112")

    def create_config(**kwargs):
        return kwargs

    return SimpleNamespace(
        ArmModel=SimpleNamespace(NERO="nero"),
        NeroFW=nero_fw,
        create_agx_arm_config=create_config,
    )


def test_create_nero_arm_config_selects_v120() -> None:
    assert NERO_FIRMWARE_PROFILE == "v120"
    assert create_nero_arm_config(fake_sdk(), "can7") == {
        "robot": "nero",
        "firmeware_version": "v120",
        "channel": "can7",
    }


def test_create_nero_arm_config_rejects_stale_sdk() -> None:
    with pytest.raises(RuntimeError, match=r"NeroFW\.V120"):
        create_nero_arm_config(fake_sdk(with_v120=False), "can0")
