"""Device orchestration tests without CAN or real iceoryx2 resources."""

from __future__ import annotations

import pytest
from rollio_device_nero.config import ArmChannelConfig, RuntimeConfig
from rollio_device_nero.runtime import device


def arm_config() -> RuntimeConfig:
    return RuntimeConfig(
        bus_root="nero",
        device_id="can0",
        interface="can0",
        arm=ArmChannelConfig(mode="command-following"),
        gripper=None,
    )


def test_run_device_initializes_ipc_before_connecting_hardware(monkeypatch) -> None:
    events: list[str] = []

    class FakeRobot:
        def disconnect(self) -> None:
            events.append("disconnect")

    class FakeController:
        def __init__(self, **_kwargs) -> None:
            events.append("controller")

        def run(self, *, stop_check) -> None:
            assert not stop_check()
            events.append("run")

    monkeypatch.setattr(device, "NeroModel", lambda **_kwargs: events.append("model") or object())
    monkeypatch.setattr(device, "ArmIox", lambda **_kwargs: events.append("ipc") or object())
    monkeypatch.setattr(
        device, "create_robot", lambda _interface: events.append("connect") or FakeRobot()
    )
    monkeypatch.setattr(device, "enable_robot", lambda _robot: events.append("enable") or True)
    monkeypatch.setattr(device, "AgxArmBackend", lambda _robot: object())
    monkeypatch.setattr(device, "ArmController", FakeController)
    monkeypatch.setattr(device, "install_shutdown_handler", lambda _stop: events.append("handler"))
    monkeypatch.setattr(device, "mask_shutdown_signals", lambda: events.append("mask"))

    assert device.run_device(arm_config()) == 0
    assert events.index("ipc") < events.index("connect")
    assert events[-2:] == ["mask", "disconnect"]


def test_ipc_failure_does_not_connect_hardware(monkeypatch) -> None:
    connected = False

    def fail_ipc(**_kwargs):
        raise RuntimeError("ipc unavailable")

    def connect(_interface):
        nonlocal connected
        connected = True
        raise AssertionError("hardware must not be touched")

    monkeypatch.setattr(device, "NeroModel", lambda **_kwargs: object())
    monkeypatch.setattr(device, "ArmIox", fail_ipc)
    monkeypatch.setattr(device, "create_robot", connect)

    with pytest.raises(RuntimeError, match="ipc unavailable"):
        device.run_device(arm_config())

    assert not connected
