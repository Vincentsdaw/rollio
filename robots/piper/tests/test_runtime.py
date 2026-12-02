import signal
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from rollio_device_piper.backend import PositionFeedback
from rollio_device_piper.config import parse_runtime_config
from rollio_device_piper.runtime import StatePump, run_device


def runtime_config():
    return parse_runtime_config(
        {
            "driver": "piper",
            "id": "can0",
            "interface": "can0",
            "bus_root": "piper-test",
            "channels": [
                {
                    "channel_type": "arm",
                    "publish_states": ["joint_position"],
                    "control_frequency_hz": 100,
                },
                {
                    "channel_type": "gripper",
                    "publish_states": ["parallel_position"],
                    "control_frequency_hz": 50,
                },
            ],
        }
    )


class PumpTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.ipc = Mock(spec=["publish", "publish_pose", "publish_mode", "shutdown_requested"])
        self.ipc.shutdown_requested.return_value = False
        self.pump = StatePump(runtime_config(), object(), self.ipc, clock=lambda: self.now)
        joint = patch("rollio_device_piper.runtime.read_joint_feedback")
        gripper = patch("rollio_device_piper.runtime.read_gripper_feedback")
        self.joint = joint.start()
        self.gripper = gripper.start()
        self.addCleanup(joint.stop)
        self.addCleanup(gripper.stop)
        self.joint.return_value = PositionFeedback(1000.0, (0.0,) * 6)
        self.gripper.return_value = PositionFeedback(1000.0, (0.0,))

    def test_timestamp_and_zero_values_are_published(self):
        self.assertTrue(self.pump.step())
        self.ipc.publish.assert_any_call("arm", 1_000_000_000, [0.0] * 6)
        self.ipc.publish.assert_any_call("gripper", 1_000_000_000, [0.0])

    def test_repeated_and_older_feedback_is_not_republished(self):
        self.pump.step()
        self.now = 0.03
        self.pump.step()
        self.joint.return_value = PositionFeedback(999.9, (0.0,) * 6)
        self.now = 0.06
        self.pump.step()
        self.assertEqual(self.ipc.publish.call_count, 2)

    def test_channels_have_independent_rates(self):
        self.pump.step()
        self.now = 0.011
        self.joint.return_value = PositionFeedback(1000.01, (0.1,) * 6)
        self.pump.step()
        self.assertEqual(self.joint.call_count, 2)
        self.assertEqual(self.gripper.call_count, 1)

    def test_startup_timeout(self):
        self.joint.return_value = self.gripper.return_value = None
        self.pump.step()
        self.assertEqual(self.ipc.publish.call_count, 0)
        self.now = 5.01
        with self.assertRaisesRegex(RuntimeError, "arm: no fresh feedback"):
            self.pump.step()

    def test_feedback_stall_is_an_error(self):
        self.pump.step()
        self.now = 0.51
        with self.assertRaisesRegex(RuntimeError, "no fresh feedback"):
            self.pump.step()
        self.assertEqual(self.ipc.publish.call_count, 2)

    def test_shutdown_stops_before_reading(self):
        self.ipc.shutdown_requested.return_value = True
        self.assertFalse(self.pump.step())
        self.joint.assert_not_called()
        self.gripper.assert_not_called()

    def test_graceful_home_keeps_publishing_and_checking_freshness_after_shutdown(self):
        self.ipc.shutdown_requested.return_value = True
        self.assertTrue(self.pump.step(ignore_shutdown=True))
        self.assertEqual(self.ipc.publish.call_count, 2)
        self.now = 0.51
        with self.assertRaisesRegex(RuntimeError, "no fresh feedback"):
            self.pump.step(ignore_shutdown=True)

    def test_disabled_channels_are_not_polled(self):
        config = runtime_config()
        config = type(config)(config.device_id, config.interface, config.bus_root, config.arm, None)
        pump = StatePump(config, object(), self.ipc, clock=lambda: self.now)
        pump.step()
        self.gripper.assert_not_called()

    def test_fk_uses_same_measured_angles_and_timestamp_as_joint_publication(self):
        from dataclasses import replace

        config = runtime_config()
        config = replace(
            config, arm=replace(config.arm, publish_states=("joint_position", "end_effector_pose"))
        )
        model = Mock(spec=["end_effector_pose7"])
        model.end_effector_pose7.return_value = [0.1, 0.2, 0.3, 0, 0, 0, 1]
        reader = Mock(return_value=PositionFeedback(1000.0, (0.1,) * 6))
        pump = StatePump(
            config, object(), self.ipc, clock=lambda: self.now, model=model, joint_reader=reader
        )
        pump.step()
        model.end_effector_pose7.assert_called_once_with((0.1,) * 6)
        self.ipc.publish.assert_any_call("arm", 1_000_000_000, [0.1] * 6)
        self.ipc.publish_pose.assert_called_once_with(
            1_000_000_000, model.end_effector_pose7.return_value
        )
        self.now += 0.02
        pump.step()
        self.assertEqual(self.ipc.publish_pose.call_count, 1)

    def test_pose_only_config_and_missing_joint_group_do_not_publish_joint_or_false_fk(self):
        from dataclasses import replace

        config = runtime_config()
        config = replace(
            config, arm=replace(config.arm, publish_states=("end_effector_pose",)), gripper=None
        )
        model = Mock(spec=["end_effector_pose7"])
        reader = Mock(return_value=None)
        pump = StatePump(
            config, object(), self.ipc, clock=lambda: self.now, model=model, joint_reader=reader
        )
        pump.step()
        self.ipc.publish.assert_not_called()
        self.ipc.publish_pose.assert_not_called()
        model.end_effector_pose7.assert_not_called()
        reader.return_value = PositionFeedback(1000.0, (0.1,) * 6)
        self.now = 0.02
        pump.step()
        self.ipc.publish.assert_not_called()
        self.ipc.publish_pose.assert_called_once()


class LifecycleTests(unittest.TestCase):
    def test_cleanup_and_no_motion_calls_on_normal_exit_and_connect_failure(self):
        for fail in [False, True]:
            with self.subTest(fail=fail):
                piper = Mock(spec=["ConnectPort", "DisconnectPort"])
                if fail:
                    piper.ConnectPort.side_effect = RuntimeError("connect failed")
                sdk = SimpleNamespace(C_PiperInterface_V3=Mock(return_value=piper))
                ipc = Mock()
                ipc.shutdown_requested.return_value = True
                original = signal.getsignal(signal.SIGINT)
                with (
                    patch.dict(sys.modules, {"piper_sdk": sdk}),
                    patch("rollio_device_piper.ipc.transport.ReadOnlyIpc", return_value=ipc),
                ):
                    if fail:
                        with self.assertRaisesRegex(RuntimeError, "connect failed"):
                            run_device(runtime_config())
                    else:
                        self.assertEqual(run_device(runtime_config()), 0)
                piper.ConnectPort.assert_called_once_with(piper_init=False)
                piper.DisconnectPort.assert_called_once_with()
                ipc.close.assert_called_once_with()
                self.assertEqual(signal.getsignal(signal.SIGINT), original)

    def test_ipc_failure_does_not_open_can(self):
        sdk = SimpleNamespace(C_PiperInterface_V3=Mock())
        with (
            patch.dict(sys.modules, {"piper_sdk": sdk}),
            patch(
                "rollio_device_piper.ipc.transport.ReadOnlyIpc",
                side_effect=RuntimeError("IPC failed"),
            ),
            self.assertRaisesRegex(RuntimeError, "IPC failed"),
        ):
            run_device(runtime_config())
        sdk.C_PiperInterface_V3.assert_not_called()
