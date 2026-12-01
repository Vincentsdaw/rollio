import importlib.util
import math
import struct
import sys
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from rollio_device_piper.kinematics import pose_error, rpy_pose7
from rollio_device_piper.kinematics_feedback import FeedbackCollector, KinematicsBackend


def frame(can_id, a=0, b=0, **overrides):
    values = dict(
        arbitration_id=can_id,
        data=struct.pack(">ii", a, b),
        timestamp=1000.0,
        is_error_frame=False,
        is_remote_frame=False,
        is_extended_id=False,
    )
    values.update(overrides)
    return SimpleNamespace(**values)


class CollectorTests(unittest.TestCase):
    def setUp(self):
        self.mono = 1.0
        self.wall = 1000.0
        self.collector = FeedbackCollector(clock=lambda: self.mono, wall_clock=lambda: self.wall)

    def fill(self):
        for can_id, values in [
            (0x2A5, (1000, -2000)),
            (0x2A6, (3000, -4000)),
            (0x2A7, (5000, -6000)),
            (0x2A2, (100000, -200000)),
            (0x2A3, (300000, 10000)),
            (0x2A4, (-20000, 30000)),
        ]:
            self.collector.record(frame(can_id, *values))

    def test_six_fresh_pairs_decode_signed_units_and_rpy(self):
        self.fill()
        sample = self.collector.snapshot()
        for actual, deg in zip(sample.joints.values, [1, -2, 3, -4, 5, -6], strict=True):
            self.assertAlmostEqual(actual, math.radians(deg))
        ref = rpy_pose7([0.1, -0.2, 0.3, *map(math.radians, [10, -20, 30])])
        self.assertLess(pose_error(sample.end_pose.values, ref)[0], 1e-12)
        self.assertLess(pose_error(sample.end_pose.values, ref)[1], 1e-7)

    def test_missing_or_stale_pair_is_not_hidden_by_other_fresh_pairs(self):
        self.fill()
        self.mono += 0.21
        self.wall += 0.21
        for can_id in range(0x2A2, 0x2A8):
            if can_id != 0x2A6:
                self.collector.record(frame(can_id, timestamp=self.wall))
        self.assertIsNone(self.collector.read_joints())
        self.assertIsNone(self.collector.snapshot())

    def test_end_pose_is_not_required_for_runtime_joint_fk(self):
        for can_id in (0x2A5, 0x2A6, 0x2A7):
            self.collector.record(frame(can_id))
        self.assertIsNotNone(self.collector.read_joints())
        self.assertIsNone(self.collector.snapshot())

    def test_cross_group_skew_is_bounded_even_when_each_group_is_valid(self):
        self.fill()
        self.mono += 0.05
        self.wall += 0.05
        for can_id in (0x2A5, 0x2A6, 0x2A7):
            self.collector.record(frame(can_id, timestamp=self.wall))
        self.assertIsNotNone(self.collector.read_joints())
        self.assertIsNone(self.collector.snapshot())

    def test_bad_frames_invalidate_previous_value_and_queued_old_data_is_rejected(self):
        for overrides in [
            {"data": b"short"},
            {"is_remote_frame": True},
            {"is_error_frame": True},
            {"is_extended_id": True},
            {"timestamp": 999.0},
            {"timestamp": 1000.1},
            {"timestamp": math.nan},
            {"data": struct.pack(">ii", 3_000_001, 0)},
        ]:
            with self.subTest(overrides=overrides):
                self.fill()
                self.collector.record(frame(0x2A5, **overrides))
                self.assertIsNone(self.collector.read_joints())
        self.collector.record(None)
        self.collector.record(frame(0x123))

    def test_pose_abnormal_fields_invalidate_group(self):
        for can_id, a, b in [(0x2A2, 1_000_001, 0), (0x2A3, 0, 361_001), (0x2A4, 361_001, 0)]:
            self.fill()
            self.collector.record(frame(can_id, a, b))
            self.assertIsNone(self.collector.snapshot())


class ConnectionTests(unittest.TestCase):
    def test_sdk_singleton_reconnect_gets_new_collector_and_active_owner_is_rejected(self):
        class SingletonSdk:
            instance = None

            def __new__(cls, interface):
                if cls.instance is None:
                    cls.instance = super().__new__(cls)
                return cls.instance

            def __init__(self, interface):
                pass

            def ConnectPort(self, **kwargs):  # noqa: N802
                self.ParseCANFrame(frame(0x2A5, timestamp=time.time()))

            def ParseCANFrame(self, message):  # noqa: N802
                pass

            def DisconnectPort(self):  # noqa: N802
                pass

        with patch.dict(
            sys.modules, {"piper_sdk": SimpleNamespace(C_PiperInterface_V3=SingletonSdk)}
        ):
            first = KinematicsBackend.connect("fake_can")
            with self.assertRaisesRegex(RuntimeError, "already owned"):
                KinematicsBackend.connect("fake_can")
            first.close()
            second = KinematicsBackend.connect("fake_can")
            self.assertIs(first.piper, second.piper)
            self.assertIsNot(first.collector, second.collector)
            self.assertIn(0x2A5, second.collector.frames)
            second.close()

    def test_receive_only_connect_callback_and_cleanup(self):
        calls = []

        class FakeSdk:
            def __init__(self, interface):
                calls.append(("create", interface))

            def ConnectPort(self, **kwargs):  # noqa: N802
                calls.append(("connect", kwargs))
                self.ParseCANFrame(frame(0x2A5, timestamp=time.time()))

            def ParseCANFrame(self, message):  # noqa: N802
                calls.append(("parse", message.arbitration_id))

            def DisconnectPort(self):  # noqa: N802
                calls.append(("close",))

        with patch.dict(sys.modules, {"piper_sdk": SimpleNamespace(C_PiperInterface_V3=FakeSdk)}):
            backend = KinematicsBackend.connect("fake_can")
            self.assertIn(0x2A5, backend.collector.frames)
            backend.close()
        self.assertEqual(
            calls,
            [
                ("create", "fake_can"),
                ("connect", {"piper_init": False}),
                ("parse", 0x2A5),
                ("close",),
            ],
        )

    def test_connect_failure_disconnects_without_recovery_or_stop(self):
        disconnected = Mock()

        class FakeSdk:
            def __init__(self, interface):
                pass

            def ConnectPort(self, **kwargs):  # noqa: N802
                raise RuntimeError("connection failed")

            DisconnectPort = disconnected

        with (
            patch.dict(sys.modules, {"piper_sdk": SimpleNamespace(C_PiperInterface_V3=FakeSdk)}),
            self.assertRaisesRegex(RuntimeError, "connection failed"),
        ):
            KinematicsBackend.connect("fake_can")
        disconnected.assert_called_once_with()

    @unittest.skipUnless(importlib.util.find_spec("piper_sdk"), "installed SDK required")
    def test_fields_match_installed_sdk_parser_without_opening_can(self):
        from piper_sdk import C_PiperInterface_V3

        sdk = C_PiperInterface_V3("piper_fk_offline_parser", can_auto_init=False, judge_flag=False)
        collector = FeedbackCollector()
        # Parse real protocol bytes in memory. No ConnectPort call occurs.
        for can_id, a, b in [
            (0x2A2, 100000, -200000),
            (0x2A3, 300000, 10000),
            (0x2A4, -20000, 30000),
            (0x2A5, 1000, -2000),
            (0x2A6, 3000, -4000),
            (0x2A7, 5000, -6000),
        ]:
            message = frame(can_id, a, b, timestamp=time.time())
            sdk.ParseCANFrame(message)
            collector.record(message)
        state = sdk.GetArmEndPoseMsgs().end_pose
        reference = rpy_pose7(
            [
                state.X_axis * 1e-6,
                state.Y_axis * 1e-6,
                state.Z_axis * 1e-6,
                *[math.radians(v * 0.001) for v in (state.RX_axis, state.RY_axis, state.RZ_axis)],
            ]
        )
        sample = collector.snapshot()
        self.assertLess(pose_error(sample.end_pose.values, reference)[0], 1e-12)
        self.assertLess(pose_error(sample.end_pose.values, reference)[1], 1e-7)
        joint = sdk.GetArmJointMsgs().joint_state
        self.assertEqual(
            sample.joints.values,
            tuple(math.radians(getattr(joint, f"joint_{i}") * 0.001) for i in range(1, 7)),
        )
