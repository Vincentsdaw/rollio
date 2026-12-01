"""Offline, end-to-end PoseTarget -> encoded joints -> gripper TCP replay."""

import math
import unittest

from rollio_device_piper.kinematics import PiperModel, pose_error
from rollio_device_piper.motion import JointLimits
from rollio_device_piper.targets import PoseTarget, TargetCache
from test_ik import HAS_PIN, piper_report

# Final feedback from the field following session; synthetic targets below.
FIELD_Q = (0.066060712, 0.50883329, -0.66453411, -0.92457072, 0.52272611, 1.16422188)


@unittest.skipUnless(HAS_PIN, "requires Pinocchio")
class TrackingTests(unittest.TestCase):
    def setUp(self):
        self.model = PiperModel()
        self.limits = JointLimits.from_report(piper_report(), "can0")

    def test_pure_lateral_sweep_and_reversal_at_zero_and_field_pose(self):
        for initial in ((0.0,) * 6, FIELD_Q):
            for sign in (1, -1):
                with self.subTest(initial=initial, sign=sign):
                    cache = TargetCache(self.limits, initial, model=self.model)
                    origin = self.model.end_effector_pose7(cache.goal)
                    for i in [*range(1, 31), *range(29, -1, -1)]:
                        goal = origin.copy()
                        goal[1] += sign * i / 1000
                        previous = cache.goal
                        cache.offer(PoseTarget(tuple(goal)), previous)
                        actual = self.model.end_effector_pose7(cache.goal)
                        self.limits.check(cache.goal)
                        self.assertLess(
                            max(abs(a - b) for a, b in zip(cache.goal, previous, strict=True)),
                            math.radians(1.001),
                        )
                        self.assertLess(math.dist(actual[:3], goal[:3]), 0.002)
                        self.assertLess(abs(actual[0] - origin[0]), 0.001)
                        self.assertLess(abs(actual[2] - origin[2]), 0.001)
                        self.assertLess(pose_error(actual, goal)[1], math.radians(10))
                    self.assertEqual(cache.rejected_updates, 0)

    def test_wrist_rotation_tracks_in_both_directions_while_tcp_stays_put(self):
        cache = TargetCache(self.limits, FIELD_Q, model=self.model)
        # Physical J6 roll about local tool axis leaves the 133 mm TCP fixed.
        for degrees in [*range(1, 13), *range(11, -13, -1)]:
            q = (*FIELD_Q[:5], FIELD_Q[5] + math.radians(degrees))
            goal = self.model.end_effector_pose7(q)
            cache.offer(PoseTarget(tuple(goal)), cache.goal)
            pos, angle = pose_error(self.model.end_effector_pose7(cache.goal), goal)
            self.assertLess(pos, 0.0005)
            self.assertLess(angle, math.radians(1.1))

    def test_no_new_pose_holds_and_stalled_feedback_cannot_wind_up(self):
        cache = TargetCache(self.limits, FIELD_Q, model=self.model)
        q0 = cache.goal
        q = (*q0[:5], q0[5] + math.radians(45))
        goal = PoseTarget(tuple(self.model.end_effector_pose7(q)))
        for _ in range(60):
            cache.offer(goal, q0)
            self.assertLessEqual(
                max(abs(a - b) for a, b in zip(q0, cache.goal, strict=True)), math.radians(7.001)
            )
        self.assertGreater(cache.goal[5] - q0[5], math.radians(5))
        previous = cache.goal
        cache.offer(None, q0)
        self.assertEqual(cache.goal, previous)
        with self.assertRaisesRegex(RuntimeError, "cancelled"):
            cache.offer(goal, q0, cancelled=lambda: True)
        self.assertEqual(cache.goal, previous)
