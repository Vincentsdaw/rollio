"""Offline command-following tests for the AGX Nero arm controller."""

from __future__ import annotations

import numpy as np
import rollio_device_nero.runtime.arm as arm_runtime
from rollio_device_nero.config import ArmChannelConfig
from rollio_device_nero.ipc.types import JointVector15, Pose7
from rollio_device_nero.query import ARM_JOINT_POSITION_MAX, ARM_JOINT_POSITION_MIN
from rollio_device_nero.runtime.arm import MAX_COMMAND_JOINT_DELTA_RAD, ArmController


class FakeBackend:
    def __init__(self) -> None:
        self.q_meas = np.zeros(7, dtype=float)
        self.move_calls: list[tuple[int, float, float, float, float, float]] = []

    def get_joint_angles_array(self) -> np.ndarray:
        return self.q_meas.copy()

    def get_joint_velocities_array(self):
        return None

    def get_joint_efforts_array(self):
        return None

    def move_mit(
        self,
        joint_index: int,
        p_des: float,
        v_des: float,
        kp: float,
        kd: float,
        t_ff: float,
    ) -> None:
        self.move_calls.append((joint_index, p_des, v_des, kp, kd, t_ff))


class FakeModel:
    def gravity_torques_clipped(self, _q_meas: np.ndarray) -> np.ndarray:
        return np.zeros(7, dtype=float)


class FakeIpc:
    def __init__(self) -> None:
        self.joint_commands: list[JointVector15] = []
        self.end_pose_commands: list[Pose7] = []
        self.published_modes: list[int] = []
        self.joint_position_ik_actions: list[JointVector15] = []

    def poll_mode_change(self):
        return None

    def publish_mode(self, mode_value: int) -> None:
        self.published_modes.append(mode_value)

    def poll_joint_position_command(self):
        return self.joint_commands.pop(0) if self.joint_commands else None

    def poll_joint_mit_command(self):
        return None

    def poll_end_pose_command(self):
        return self.end_pose_commands.pop(0) if self.end_pose_commands else None

    def publish_joint_position(self, _msg) -> None:
        pass

    def publish_joint_position_ik(self, msg: JointVector15) -> None:
        self.joint_position_ik_actions.append(msg)

    def publish_joint_velocity(self, _msg) -> None:
        pass

    def publish_joint_effort(self, _msg) -> None:
        pass

    def publish_end_effector_pose(self, _msg) -> None:
        pass

    def shutdown_requested(self) -> bool:
        return False


def _controller(backend: FakeBackend, ipc: FakeIpc, *, ik_solver=None) -> ArmController:
    return ArmController(
        backend=backend,
        ipc=ipc,
        model=FakeModel(),
        config=ArmChannelConfig(
            mode="command-following",
            publish_states=["joint_position"],
        ),
        ik_solver=ik_solver,
    )


def _sent_positions(backend: FakeBackend) -> np.ndarray:
    return np.asarray([call[1] for call in backend.move_calls[-7:]])


def test_joint_target_walks_toward_goal_with_native_delta_clamp() -> None:
    backend = FakeBackend()
    ipc = FakeIpc()
    target = np.asarray([1.0, -1.0, 1.5, 1.25, -1.5, 0.5, 1.0])
    ipc.joint_commands.append(JointVector15.from_values(1, target.tolist()))
    controller = _controller(backend, ipc)

    controller.step()
    first = _sent_positions(backend)
    controller.step()
    second = _sent_positions(backend)

    expected_direction = np.sign(target)
    np.testing.assert_allclose(first, expected_direction * MAX_COMMAND_JOINT_DELTA_RAD)
    np.testing.assert_allclose(second, expected_direction * (2.0 * MAX_COMMAND_JOINT_DELTA_RAD))


def test_cartesian_ik_target_uses_native_delta_clamp() -> None:
    backend = FakeBackend()
    ipc = FakeIpc()
    q_target = np.asarray([1.0, -1.0, 1.5, 1.25, -1.5, 0.5, 1.0])

    def fake_ik(_model, _target, *, q0, q_anchor):
        assert q0.shape == (7,)
        assert q_anchor.shape == (7,)
        return q_target.copy(), True, 0.0

    ipc.end_pose_commands.append(Pose7.from_values(1, [0.4, 0.0, 0.3, 0.0, 0.0, 0.0, 1.0]))
    controller = _controller(backend, ipc, ik_solver=fake_ik)

    controller.step()

    np.testing.assert_allclose(
        _sent_positions(backend), np.sign(q_target) * MAX_COMMAND_JOINT_DELTA_RAD
    )
    assert len(ipc.joint_position_ik_actions) == 1
    action = ipc.joint_position_ik_actions[0]
    assert action.len == 7
    np.testing.assert_allclose(list(action.values[: action.len]), q_target)


def test_partial_finite_ik_publishes_joint_limited_action() -> None:
    backend = FakeBackend()
    ipc = FakeIpc()
    raw_target = np.asarray([100.0, -100.0, 1.0, -1.0, 0.5, -0.5, 0.25])

    def fake_ik(_model, _target, *, q0, q_anchor):
        return raw_target.copy(), False, 0.2

    ipc.end_pose_commands.append(Pose7.from_values(1, [0.4, 0.0, 0.3, 0.0, 0.0, 0.0, 1.0]))
    controller = _controller(backend, ipc, ik_solver=fake_ik)

    controller.step()

    action = ipc.joint_position_ik_actions[0]
    expected = np.clip(
        raw_target,
        np.asarray(ARM_JOINT_POSITION_MIN),
        np.asarray(ARM_JOINT_POSITION_MAX),
    )
    np.testing.assert_allclose(list(action.values[: action.len]), expected)


def test_non_finite_ik_does_not_publish_action() -> None:
    backend = FakeBackend()
    ipc = FakeIpc()

    def fake_ik(_model, _target, *, q0, q_anchor):
        return np.asarray([np.nan, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]), False, np.inf

    ipc.end_pose_commands.append(Pose7.from_values(1, [0.4, 0.0, 0.3, 0.0, 0.0, 0.0, 1.0]))
    controller = _controller(backend, ipc, ik_solver=fake_ik)

    controller.step()

    assert ipc.joint_position_ik_actions == []


def test_ik_action_timestamps_remain_monotonic_when_wall_clock_regresses(monkeypatch) -> None:
    backend = FakeBackend()
    ipc = FakeIpc()

    def fake_ik(_model, _target, *, q0, q_anchor):
        return np.zeros(7), True, 0.0

    timestamps = iter([100, 99])
    monkeypatch.setattr(arm_runtime, "_unix_us", lambda: next(timestamps))
    for _ in range(2):
        ipc.end_pose_commands.append(Pose7.from_values(1, [0.4, 0.0, 0.3, 0.0, 0.0, 0.0, 1.0]))
    controller = _controller(backend, ipc, ik_solver=fake_ik)

    controller.step()
    controller.step()

    assert [msg.timestamp_us for msg in ipc.joint_position_ik_actions] == [100, 101]
