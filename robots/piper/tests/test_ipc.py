import ctypes
import re
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from rollio_device_piper.ipc import services
from rollio_device_piper.ipc.transport import MotionIpc, ReadOnlyIpc, drain_latest
from rollio_device_piper.ipc.types import (
    ControlEvent,
    DeviceChannelMode,
    JointVector15,
    ParallelVector2,
    Pose7,
)


class IpcTests(unittest.TestCase):
    def test_send_exposes_local_subscriber_count_without_claiming_ack(self):
        publisher = Mock()
        sample = publisher.loan_uninit.return_value.write_payload.return_value
        sample.send.return_value = 2
        self.assertEqual(services.send(publisher, DeviceChannelMode(0)), 2)

    def test_rust_wire_layout(self):
        for payload, size, alignment in [
            (JointVector15, 136, 8),
            (ParallelVector2, 32, 8),
            (Pose7, 64, 8),
            (DeviceChannelMode, 4, 4),
            (ControlEvent, 24, 8),
        ]:
            with self.subTest(payload=payload):
                self.assertEqual(
                    (ctypes.sizeof(payload), ctypes.alignment(payload)), (size, alignment)
                )
        for payload in (JointVector15, ParallelVector2):
            self.assertEqual(payload.timestamp_us.offset, 0)
            self.assertEqual(payload.len.offset, 8)
            self.assertEqual(payload.values.offset, 16)
        self.assertEqual(ControlEvent.payload.offset, 8)
        self.assertEqual(Pose7.values.offset, 8)

    def test_pose7_serialization_and_validation(self):
        pose = [0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0]
        msg = Pose7.from_values(123, pose)
        self.assertEqual(list(msg.values), pose)
        self.assertEqual(msg.timestamp_us, 123)
        for values in (pose[:6], [0.0] * 7, [float("nan")] * 7):
            with self.assertRaises(ValueError):
                Pose7.from_values(123, values)
        with self.assertRaises(ValueError):
            Pose7.from_values(0, pose)

    def test_message_values_and_validation(self):
        msg = JointVector15.from_values(123, [0.0] * 6)
        self.assertEqual(msg.type_name(), "JointVector15")
        self.assertEqual(msg.len, 6)
        self.assertEqual(msg.timestamp_us, 123)
        gripper = ParallelVector2.from_values(456, [0.07868])
        self.assertEqual(gripper.len, 1)
        self.assertAlmostEqual(gripper.values[0], 0.07868)
        for stamp, values in [
            (0, [0.0]),
            (-1, [0.0]),
            (123, []),
            (123, [float("nan")]),
            (123, [0.0] * 16),
        ]:
            with self.subTest(stamp=stamp, values=values), self.assertRaises(ValueError):
                JointVector15.from_values(stamp, values)

    def test_topic_and_caps_match_rust_source(self):
        self.assertEqual(
            services.state_topic("piper", "arm", "joint_position"),
            "piper/arm/states/joint_position",
        )
        repo = Path(__file__).resolve().parents[3]
        rust = (repo / "rollio-bus/src/lib.rs").read_text()
        for name in [
            "STATE_BUFFER",
            "STATE_MAX_PUBLISHERS",
            "STATE_MAX_SUBSCRIBERS",
            "STATE_MAX_NODES",
        ]:
            value = re.search(rf"pub const {name}: usize = (\d+);", rust)
            self.assertIsNotNone(value)
            self.assertEqual(getattr(services, name), int(value.group(1)))

    def test_fault_marker_latches_across_shutdown_poll(self):
        from types import SimpleNamespace
        from unittest.mock import Mock

        from rollio_device_piper.ipc.transport import ReadOnlyIpc

        ipc = ReadOnlyIpc.__new__(ReadOnlyIpc)
        ipc.control = Mock()
        ipc.fault_shutdown = False

        def event(tag):
            return SimpleNamespace(payload=lambda: SimpleNamespace(contents=ControlEvent(tag)))

        ipc.control.receive.side_effect = [event(6), event(4), None, None]
        self.assertTrue(ipc._poll_shutdown())
        self.assertTrue(ipc.fault_shutdown)
        self.assertFalse(ipc._poll_shutdown())
        self.assertTrue(ipc.fault_shutdown)

    def test_shutdown_is_seen_even_if_followed_by_another_event(self):
        ipc = ReadOnlyIpc.__new__(ReadOnlyIpc)
        ipc.control = Mock()
        ipc.mode_subscribers = [Mock()]

        def sample(tag):
            return SimpleNamespace(payload=lambda: SimpleNamespace(contents=ControlEvent(tag)))

        ipc.control.receive.side_effect = [sample(4), sample(0), None]
        ipc.mode_subscribers[0].receive.side_effect = [object(), None]
        self.assertTrue(ipc.shutdown_requested())

    def test_drain_copies_loaned_sample_and_returns_latest_with_bounded_work(self):
        first = JointVector15.from_values(10, [1.0] * 6)
        second = JointVector15.from_values(20, [2.0] * 6)
        subscriber = Mock()

        def sample(payload):
            return SimpleNamespace(payload=lambda: SimpleNamespace(contents=payload))

        subscriber.receive.side_effect = [sample(first), sample(second), None]
        latest = drain_latest(subscriber, JointVector15)
        second.values[0] = 99
        self.assertEqual(latest.timestamp_us, 20)
        self.assertEqual(latest.values[0], 2)
        subscriber.receive.side_effect = None
        subscriber.receive.return_value = sample(first)
        subscriber.reset_mock()
        drain_latest(subscriber, JointVector15)
        self.assertEqual(subscriber.receive.call_count, services.STATE_BUFFER)

    def test_motion_shutdown_does_not_consume_arm_modes(self):
        ipc = MotionIpc.__new__(MotionIpc)
        ipc.control = Mock()
        ipc.control.receive.return_value = None
        ipc.mode_subscribers = [Mock()]
        self.assertFalse(ipc.shutdown_requested())
        ipc.mode_subscribers[0].receive.assert_not_called()
