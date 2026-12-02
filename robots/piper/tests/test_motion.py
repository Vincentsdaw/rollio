import copy
import itertools
import math
import unittest

from rollio_device_piper.motion import JointLimits, JointTrajectory, MotionError


def device_report():
    """Synthetic parameters only; never written as the user's device report."""
    return {
        "interface": "can0",
        "firmware": "S-V1.9-0",
        "joints": [
            {
                "joint": i,
                "angle_speed": {
                    "min_position_rad": -2.0,
                    "max_position_rad": 2.0,
                    "max_velocity_rad_s": 1.0,
                },
                "acceleration": {"max_acceleration_rad_s2": 2.0},
            }
            for i in range(1, 7)
        ],
        "gripper": None,
        "complete": False,
    }


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.report = device_report()
        self.limits = JointLimits.from_report(self.report, "can0")

    def test_joint_only_report_does_not_need_gripper(self):
        self.assertEqual(len(self.limits.minimum), 6)

    def test_missing_invalid_or_foreign_limits_never_get_defaults(self):
        changes = [
            lambda r: r.update(interface="can1"),
            lambda r: r.update(firmware="unknown"),
            lambda r: r.update(firmware="S-V1.7-0"),
            lambda r: r["joints"].pop(),
            lambda r: r["joints"][1].update(joint=1),
            lambda r: r["joints"][0].update(angle_speed=None),
            lambda r: r["joints"][0].update(acceleration=None),
            lambda r: r["joints"][0]["angle_speed"].update(max_velocity_rad_s=0),
            lambda r: r["joints"][0]["angle_speed"].update(min_position_rad=3),
            lambda r: r["joints"][0]["angle_speed"].update(max_position_rad=float("nan")),
            lambda r: r["joints"][0]["acceleration"].update(max_acceleration_rad_s2=True),
        ]
        for change in changes:
            report = copy.deepcopy(self.report)
            change(report)
            with self.subTest(report=report), self.assertRaises(MotionError):
                JointLimits.from_report(report, "can0")

    def test_rejects_bad_shape_nonfinite_and_out_of_bounds_without_clipping(self):
        for target in (
            [0] * 5,
            [0] * 7,
            [False] * 6,
            ["0"] * 6,
            [float("nan")] * 6,
            [float("inf")] * 6,
            [3] * 6,
        ):
            with self.subTest(target=target), self.assertRaises(MotionError):
                JointTrajectory.plan(self.limits, [0] * 6, target)

    def test_small_profile_has_exact_endpoints_and_monotone_bounded_samples(self):
        target = [math.radians(1), -math.radians(1), 0, 0, 0, 0]
        plan = JointTrajectory.plan(self.limits, [0] * 6, target)
        self.assertEqual(plan.sample(0), plan.start)
        self.assertEqual(plan.sample(3), plan.target)
        self.assertEqual(plan.sample(4), plan.target)
        samples = [plan.sample(i * 0.02) for i in range(151)]
        self.assertTrue(all(a[0] <= b[0] for a, b in itertools.pairwise(samples)))
        self.assertTrue(all(a[1] >= b[1] for a, b in itertools.pairwise(samples)))
        self.assertAlmostEqual(plan.describe()["delta_deg"][0], 1.0)
        self.assertLess(plan.describe()["peak_target_velocity_rad_s"][0], 0.1)

    def test_large_moves_have_no_commissioning_caps_but_use_reported_motion_limits(self):
        for degrees, duration in [(30, 3), (5, 0.6), (1, 0.5)]:
            plan = JointTrajectory.plan(self.limits, [0] * 6, [math.radians(degrees)] * 6, duration)
            self.assertAlmostEqual(math.degrees(plan.target[0]), degrees)
        for degrees, duration in [(90, 0.5), (30, 0.1)]:
            with self.subTest(degrees=degrees, duration=duration), self.assertRaises(MotionError):
                JointTrajectory.plan(self.limits, [0] * 6, [math.radians(degrees)] * 6, duration)
        for duration in [0, -1, True, float("inf"), float("nan"), 0.4, 31]:
            with self.subTest(duration=duration), self.assertRaises(MotionError):
                JointTrajectory.plan(self.limits, [0] * 6, [0] * 6, duration)

    def test_reported_velocity_and_acceleration_limits_remain_enforced(self):
        self.report["joints"][0]["angle_speed"]["max_velocity_rad_s"] = 0.001
        limits = JointLimits.from_report(self.report, "can0")
        with self.assertRaisesRegex(MotionError, "velocity"):
            JointTrajectory.plan(limits, [0] * 6, [math.radians(1)] * 6)
        self.report["joints"][0]["angle_speed"]["max_velocity_rad_s"] = 1
        self.report["joints"][0]["acceleration"]["max_acceleration_rad_s2"] = 0.001
        limits = JointLimits.from_report(self.report, "can0")
        with self.assertRaisesRegex(MotionError, "acceleration"):
            JointTrajectory.plan(limits, [0] * 6, [math.radians(1)] * 6)

    def test_wire_rounding_must_also_fit_bounds(self):
        self.report["joints"][0]["angle_speed"]["max_position_rad"] = math.radians(0.0006)
        limits = JointLimits.from_report(self.report, "can0")
        with self.assertRaisesRegex(MotionError, "encoded target"):
            limits.quantize([math.radians(0.0006), 0, 0, 0, 0, 0])

    def test_outside_start_is_preserved_as_feedback_but_samples_are_bounded(self):
        self.report["joints"][1]["angle_speed"]["min_position_rad"] = 0
        self.report["joints"][2]["angle_speed"]["max_position_rad"] = 0
        limits = JointLimits.from_report(self.report, "can0")
        start = [-1.408428, -0.033249, 0.039479, 0.044733, 0.427239, -0.020665]
        plan = JointTrajectory.plan(limits, start, limits.clip(start))
        self.assertLess(plan.start[1], 0)
        self.assertGreater(plan.start[2], 0)
        for t in (0, 0.5, 1, 2, 3):
            limits.check(plan.sample(t))

    def test_target_clip_rounds_toward_inside_at_non_aligned_bounds(self):
        for sign in (-1, 1):
            self.limits.check(self.limits.clip((sign * 10.0,) * 6))
        with self.assertRaises(MotionError):
            self.limits.clip((math.nan,) * 6)

    def test_invalid_target_is_still_labelled_target(self):
        with self.assertRaisesRegex(MotionError, "^target: joint 1"):
            JointTrajectory.plan(self.limits, [0] * 6, [3, 0, 0, 0, 0, 0])
