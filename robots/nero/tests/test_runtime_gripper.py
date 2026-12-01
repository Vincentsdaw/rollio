"""Offline mode-behaviour tests for the AGX Nero gripper controller."""

from __future__ import annotations

from rollio_device_nero.config import GripperChannelConfig
from rollio_device_nero.ipc.types import (
    DEVICE_CHANNEL_MODE_COMMAND_FOLLOWING,
    DEVICE_CHANNEL_MODE_DISABLED,
    DEVICE_CHANNEL_MODE_FREE_DRIVE,
    ParallelMitCommand2,
    ParallelVector2,
)
from rollio_device_nero.runtime.gripper import MAX_WIDTH_M, GripperController


class FakeBackend:
    def __init__(self) -> None:
        self.disable_calls = 0
        self.move_calls: list[tuple[float, float]] = []

    def get_gripper_feedback(self):
        return None

    def disable_gripper(self) -> bool:
        self.disable_calls += 1
        return True

    def move_gripper_m(self, value: float, force: float) -> None:
        self.move_calls.append((value, force))


class FakeIpc:
    def __init__(self) -> None:
        self.mode_changes: list[int] = []
        self.mode_values: list[int] = []
        self.position_commands: list[object] = []
        self.mit_commands: list[object] = []

    def poll_mode_change(self) -> int | None:
        return self.mode_changes.pop(0) if self.mode_changes else None

    def publish_mode(self, mode_value: int) -> None:
        self.mode_values.append(mode_value)

    def poll_parallel_position_command(self):
        return self.position_commands.pop(0) if self.position_commands else None

    def poll_parallel_mit_command(self):
        return self.mit_commands.pop(0) if self.mit_commands else None

    def publish_parallel_position(self, msg) -> None:
        del msg

    def publish_parallel_effort(self, msg) -> None:
        del msg

    def shutdown_requested(self) -> bool:
        return False


def test_free_drive_hardware_disables_once_without_position_command() -> None:
    backend = FakeBackend()
    controller = GripperController(
        backend=backend,
        ipc=FakeIpc(),
        config=GripperChannelConfig(mode="free-drive"),
    )

    controller.step()
    controller.step()

    assert backend.disable_calls == 1
    assert backend.move_calls == []


def test_disabled_opens_once_to_max_width_and_discards_policy_commands() -> None:
    backend = FakeBackend()
    ipc = FakeIpc()
    ipc.position_commands.append(object())
    ipc.mit_commands.append(object())
    controller = GripperController(
        backend=backend,
        ipc=ipc,
        config=GripperChannelConfig(mode="disabled", default_force_n=1.5),
    )

    first = controller.step()
    second = controller.step()

    assert backend.disable_calls == 0
    assert backend.move_calls == [(MAX_WIDTH_M, 1.5)]
    assert first.sent_target_m == MAX_WIDTH_M
    assert first.sent_force_n == 1.5
    assert second.sent_target_m is None
    assert second.sent_force_n is None


def test_each_mode_reentry_reissues_its_one_shot_hardware_command() -> None:
    backend = FakeBackend()
    ipc = FakeIpc()
    controller = GripperController(
        backend=backend,
        ipc=ipc,
        config=GripperChannelConfig(mode="disabled"),
    )

    controller.step()
    ipc.mode_changes.append(DEVICE_CHANNEL_MODE_FREE_DRIVE)
    controller.step()
    ipc.mode_changes.append(DEVICE_CHANNEL_MODE_DISABLED)
    controller.step()

    assert backend.disable_calls == 1
    assert backend.move_calls == [(MAX_WIDTH_M, 1.0), (MAX_WIDTH_M, 1.0)]


def test_command_following_preserves_native_gripper_width_clip() -> None:
    backend = FakeBackend()
    ipc = FakeIpc()
    controller = GripperController(
        backend=backend,
        ipc=ipc,
        config=GripperChannelConfig(mode="command-following", default_force_n=1.25),
    )

    ipc.position_commands.append(ParallelVector2.from_values(1, [0.35]))
    first = controller.step()

    mit = ParallelMitCommand2()
    mit.timestamp_us = 2
    mit.len = 1
    mit.position[0] = -0.25
    mit.kp[0] = 2.5
    ipc.mit_commands.append(mit)
    second = controller.step()

    assert controller.mode_value == DEVICE_CHANNEL_MODE_COMMAND_FOLLOWING
    assert backend.move_calls == [(MAX_WIDTH_M, 1.25), (0.0, 2.5)]
    assert first.sent_target_m == MAX_WIDTH_M
    assert second.sent_target_m == 0.0
