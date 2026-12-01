import importlib.util
import math
import random
import unittest
from dataclasses import replace

from rollio_device_piper.ik import POSITION_TOLERANCE_M, ROTATION_TOLERANCE_RAD, solve
from rollio_device_piper.kinematics import PiperModel, pose_error, validate_pose7
from rollio_device_piper.motion import JointLimits, MotionError
from test_motion import device_report

HAS_PIN = importlib.util.find_spec("pinocchio") is not None
REFERENCE_Q = (
    -0.07005751617505239,
    0.007976154681614086,
    -0.008569566627292158,
    0.023125612588924867,
    0.4525289684570898,
    0.016807520696705394,
)


def piper_report():
    """Synthetic report matching field-reported ranges; no access to user files."""
    report = device_report()
    bounds = [(-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-170, 170)]
    for joint, (lower, upper) in zip(report["joints"], bounds, strict=True):
        joint["angle_speed"]["min_position_rad"] = math.radians(lower)
        joint["angle_speed"]["max_position_rad"] = math.radians(upper)
    return report


class IkInputTests(unittest.TestCase):
    def test_pose_normalization_and_invalid_input(self):
        self.assertEqual(
            validate_pose7([0.1, 0.2, 0.3, 0, 0, 0, -2]), (0.1, 0.2, 0.3, 0.0, 0.0, 0.0, -1.0)
        )
        for values in (
            [0] * 6,
            [0] * 8,
            [0] * 7,
            [math.nan] * 7,
            [math.inf] * 7,
            [False] * 7,
            ["0"] * 7,
        ):
            with self.subTest(values=values), self.assertRaises(ValueError):
                validate_pose7(values)

    def test_bad_seed_or_parameters_fail_before_model_access(self):
        limits = JointLimits.from_report(piper_report(), "can0")
        for changes in [
            {"q0": [0] * 5},
            {"q0": [math.nan] * 6},
            {"q0": [False] * 6},
            {"q0": [9] * 6},
            {"max_iter": 0},
            {"max_iter": True},
            {"damping": 0},
            {"damping": math.nan},
            {"damping": True},
        ]:
            args = {"q0": [0] * 6, "limits": limits, **changes}
            with self.subTest(changes=changes), self.assertRaises((ValueError, MotionError)):
                solve(object(), [0, 0, 0, 0, 0, 0, 1], **args)


@unittest.skipUnless(HAS_PIN, "IK requires Pinocchio (uv sync in robots/piper)")
class SolverTests(unittest.TestCase):
    def setUp(self):
        self.model = PiperModel()
        self.limits = JointLimits.from_report(piper_report(), "can0")

    def assert_pose(self, result, target):
        position, rotation = pose_error(
            self.model.end_effector_pose7(result.positions_rad), validate_pose7(target)
        )
        self.assertAlmostEqual(result.position_error_m, position, places=12)
        self.assertAlmostEqual(result.rotation_error_rad, rotation, places=10)
        self.limits.check(result.positions_rad)
        self.assertEqual(
            result.converged,
            position <= POSITION_TOLERANCE_M and rotation <= ROTATION_TOLERANCE_RAD,
        )

    def test_local_frame_jacobian_matches_fk_finite_differences(self):
        import numpy as np

        q = [0.3, 0.7, -1.1, 0.4, 0.5, -0.2]
        base = self.model.forward_kinematics(q)
        jac = self.model.frame_jacobian(q)
        numeric = np.empty((6, 6))
        for i in range(6):
            shifted = q.copy()
            shifted[i] += 1e-7
            pose = self.model.forward_kinematics(shifted)
            numeric[:, i] = self.model._pin.log6(base.actInv(pose)).vector / 1e-7
        np.testing.assert_allclose(jac, numeric, atol=1e-6)

    def test_same_nonzero_target_returns_seed_and_sign_scaled_quaternion_is_equivalent(self):
        target = self.model.end_effector_pose7(REFERENCE_Q)
        target[3:] = [-2 * v for v in target[3:]]
        result = solve(self.model, target, q0=REFERENCE_Q, limits=self.limits)
        self.assertTrue(result.converged)
        self.assertEqual(result.positions_rad, REFERENCE_Q)
        self.assertEqual(result.iterations, 0)
        self.assert_pose(result, target)

    def test_small_translation_preserves_orientation_from_historical_reference_seed(self):
        # Historical pose is a numeric fixture, never assumed to be live feedback.
        target = self.model.end_effector_pose7(REFERENCE_Q)
        target[2] += 0.001
        result = solve(self.model, target, q0=REFERENCE_Q, limits=self.limits)
        self.assertTrue(result.converged, result)
        self.assert_pose(result, target)

    def test_fk_ik_fk_round_trips_across_many_poses(self):
        rng = random.Random(9041)
        for _ in range(60):
            q = [
                rng.uniform(a + 0.2, b - 0.2)
                for a, b in zip(self.limits.minimum, self.limits.maximum, strict=True)
            ]
            target = self.model.end_effector_pose7(q)
            seed = [v + rng.uniform(-0.04, 0.04) for v in q]
            result = solve(self.model, target, q0=seed, limits=self.limits)
            self.assertTrue(result.converged, result)
            self.assert_pose(result, target)

    def test_report_bounds_override_display_urdf_limits(self):
        q = [0.2, 0.7, -1.0, 0.1, 0.5, math.radians(150)]
        target = self.model.end_effector_pose7(q)
        result = solve(self.model, target, q0=q, limits=self.limits)
        self.assertTrue(result.converged)
        self.assertAlmostEqual(result.positions_rad[5], q[5])

    def test_still_target_at_singular_configuration_is_finite_and_does_not_move(self):
        q = [0.0] * 6
        target = self.model.end_effector_pose7(q)
        result = solve(self.model, target, q0=q, limits=self.limits)
        self.assertTrue(result.converged)
        self.assertEqual(result.positions_rad, tuple(q))

    def test_damped_step_at_wrist_singularity_reaches_a_small_orientation_goal(self):
        q = [0.2, 0.7, -1.0, 0, 0, 0]
        target_q = q.copy()
        target_q[5] += 0.01
        target = self.model.end_effector_pose7(target_q)
        result = solve(self.model, target, q0=q, limits=self.limits)
        self.assertTrue(result.converged, result)
        self.assertGreater(result.iterations, 0)
        self.assert_pose(result, target)

    def test_unreached_target_and_joint_saturation_never_claim_success(self):
        q = [0.1, 0.7, -1.0, 0.3, 0.4, 0.2]
        target = self.model.end_effector_pose7(q)
        target[0] = 2.0
        result = solve(self.model, target, q0=q, limits=self.limits)
        self.assertFalse(result.converged)
        self.assert_pose(result, target)
        narrow = replace(
            self.limits, minimum=tuple(v - 1e-5 for v in q), maximum=tuple(v + 1e-5 for v in q)
        )
        other_q = q.copy()
        other_q[5] += 0.05
        target = self.model.end_effector_pose7(other_q)
        result = solve(self.model, target, q0=q, limits=narrow)
        self.assertFalse(result.converged)
        narrow.check(result.positions_rad)
        self.assert_pose(result, target)

    def test_last_iteration_residual_describes_returned_q_and_repeat_solution_is_stable(self):
        q = [0.2, 0.6, -1.0, 0.3, 0.5, 0.2]
        target = self.model.end_effector_pose7([v + 0.2 for v in q])
        result = solve(self.model, target, q0=q, limits=self.limits, max_iter=1)
        self.assertFalse(result.converged)
        self.assertEqual(result.iterations, 1)
        self.assert_pose(result, target)
        result = solve(self.model, target, q0=q, limits=self.limits)
        self.assertTrue(result.converged)
        repeated = solve(self.model, target, q0=result.positions_rad, limits=self.limits)
        self.assertEqual(repeated.positions_rad, result.positions_rad)

    def test_cancellation_and_extreme_numeric_target_fail_cleanly(self):
        target = self.model.end_effector_pose7(REFERENCE_Q)
        with self.assertRaisesRegex(RuntimeError, "cancelled"):
            solve(self.model, target, q0=REFERENCE_Q, limits=self.limits, cancelled=lambda: True)
        target[0] = 1e308
        with self.assertRaisesRegex(ValueError, "finite"):
            solve(self.model, target, q0=REFERENCE_Q, limits=self.limits)
