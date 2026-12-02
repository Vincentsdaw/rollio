import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from rollio_device_piper.backend import (
    read_gripper_feedback,
    read_gripper_position_m,
    read_joint_feedback,
    read_joint_positions_rad,
)


class BackendTests(unittest.TestCase):
    def setUp(self):
        self.piper = Mock(spec=["GetArmJointMsgs", "GetArmGripperMsgs"])
        self.piper.GetArmJointMsgs.return_value = SimpleNamespace(
            time_stamp=999.9,
            joint_state=SimpleNamespace(**{f"joint_{i}": 90000 for i in range(1, 7)}),
        )
        self.piper.GetArmGripperMsgs.return_value = SimpleNamespace(
            time_stamp=999.9, gripper_state=SimpleNamespace(grippers_angle=78680)
        )
        clock = patch("rollio_device_piper.backend.time.time", return_value=1000.0)
        clock.start()
        self.addCleanup(clock.stop)

    def test_source_timestamps_and_units(self):
        joints = read_joint_feedback(self.piper)
        gripper = read_gripper_feedback(self.piper)
        self.assertEqual(joints.timestamp_s, 999.9)
        self.assertEqual(gripper.timestamp_s, 999.9)
        self.assertEqual(len(joints.values), 6)
        self.assertAlmostEqual(joints.values[0], math.pi / 2)
        self.assertAlmostEqual(gripper.values[0], 0.078680)

    def test_existing_read_helpers_still_work(self):
        self.assertEqual(len(read_joint_positions_rad(self.piper)), 6)
        self.assertAlmostEqual(read_gripper_position_m(self.piper), 0.078680)

    def test_zero_opening_is_valid(self):
        self.piper.GetArmGripperMsgs.return_value.gripper_state.grippers_angle = 0
        self.assertEqual(read_gripper_position_m(self.piper), 0.0)

    def test_invalid_and_stale_timestamps(self):
        for stamp in [0, -1, 999.49, 1000.01, float("nan"), float("inf")]:
            with self.subTest(stamp=stamp):
                self.piper.GetArmGripperMsgs.return_value.time_stamp = stamp
                self.piper.GetArmJointMsgs.return_value.time_stamp = stamp
                self.assertIsNone(read_gripper_feedback(self.piper))
                self.assertIsNone(read_joint_feedback(self.piper))

    def test_invalid_numeric_feedback(self):
        self.piper.GetArmGripperMsgs.return_value.gripper_state.grippers_angle = float("nan")
        self.assertIsNone(read_gripper_feedback(self.piper))
        self.piper.GetArmJointMsgs.return_value.joint_state.joint_3 = float("inf")
        self.assertIsNone(read_joint_feedback(self.piper))
