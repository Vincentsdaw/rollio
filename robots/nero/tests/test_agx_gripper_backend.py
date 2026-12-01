"""AGX gripper adapter tests against the current pyAgxArm feedback contract."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from rollio_device_nero.runtime.agx_backend import AgxGripperBackend


class FakeGripper:
    def __init__(self, status=None) -> None:
        self.status = status
        self.disable_calls = 0
        self.move_calls: list[tuple[float, float]] = []

    def get_gripper_status(self):
        return self.status

    def move_gripper_m(self, *, value: float, force: float) -> None:
        self.move_calls.append((value, force))

    def disable_gripper(self) -> bool:
        self.disable_calls += 1
        return True


def status(*, value: float, force: float, mode: str, timestamp: float = 1_700_000_000.25):
    return SimpleNamespace(
        msg=SimpleNamespace(value=value, force=force, mode=mode),
        timestamp=timestamp,
    )


def test_width_mode_feedback_is_already_metres() -> None:
    backend = AgxGripperBackend(FakeGripper(status(value=0.047, force=1.2, mode="width")))

    assert backend.get_gripper_position_m() == pytest.approx(0.047)
    assert backend.get_gripper_effort_n() == pytest.approx(1.2)


def test_feedback_snapshot_preserves_can_timestamp() -> None:
    backend = AgxGripperBackend(
        FakeGripper(status(value=0.047, force=1.2, mode="width", timestamp=1_234.5))
    )

    feedback = backend.get_gripper_feedback()

    assert feedback is not None
    assert feedback.timestamp_s == pytest.approx(1_234.5)
    assert feedback.position_m == pytest.approx(0.047)
    assert feedback.effort_n == pytest.approx(1.2)


def test_nero_angle_flag_feedback_is_renormalized_to_metres() -> None:
    # Current Nero gripper firmware may report mode="angle" after a width-mode
    # command while retaining the physical width count. pyAgxArm then exposes
    # 47.04 rather than 0.04704; the Rollio adapter corrects that unit mismatch.
    backend = AgxGripperBackend(FakeGripper(status(value=47.04, force=1.0, mode="angle")))

    assert backend.get_gripper_position_m() == pytest.approx(0.04704)


def test_missing_feedback_stays_missing() -> None:
    backend = AgxGripperBackend(FakeGripper())

    assert backend.get_gripper_position_m() is None
    assert backend.get_gripper_effort_n() is None
    assert backend.get_gripper_velocity_m_per_s() is None
    assert backend.get_gripper_feedback() is None


def test_width_command_uses_current_move_gripper_m_api() -> None:
    gripper = FakeGripper()
    backend = AgxGripperBackend(gripper)

    backend.move_gripper_m(0.035, 1.5)

    assert gripper.move_calls == [(0.035, 1.5)]


def test_disable_command_uses_current_disable_gripper_api() -> None:
    gripper = FakeGripper()
    backend = AgxGripperBackend(gripper)

    assert backend.disable_gripper() is True
    assert gripper.disable_calls == 1
