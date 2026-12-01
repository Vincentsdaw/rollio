import hashlib
import importlib.util
import math
import random
import unittest
from importlib import resources

from rollio_device_piper.kinematics import PiperModel, pose_error, rpy_pose7, validate_joints

HAS_PIN = importlib.util.find_spec("pinocchio") is not None
HAS_SDK = importlib.util.find_spec("piper_sdk") is not None


class PoseHelpersTests(unittest.TestCase):
    def test_invalid_angles_and_unclipped_measurements(self):
        for q in ([0] * 5, [0] * 7, [False] * 6, ["0"] * 6, [math.nan] * 6, [math.inf] * 6):
            with self.subTest(q=q), self.assertRaises(ValueError):
                validate_joints(q)
        q = [0, -0.03, 0.04, 0, 0, 0]
        self.assertEqual(validate_joints(q), tuple(q))

    def test_rpy_and_sign_invariant_rotation_distance(self):
        pose = rpy_pose7([0.1, -0.2, 0.3, 0, 0, math.pi / 2])
        self.assertAlmostEqual(pose[5], math.sqrt(0.5))
        self.assertAlmostEqual(pose[6], math.sqrt(0.5))
        opposite = [*pose[:3], *(-v for v in pose[3:])]
        self.assertEqual(pose_error(pose, opposite), (0.0, 0.0))
        position, angle = pose_error(pose, [0.1, -0.2, 0.31, 0, 0, 0, 1])
        self.assertAlmostEqual(position, 0.01)
        self.assertAlmostEqual(angle, math.pi / 2)

    def test_reject_invalid_pose(self):
        for pose in ([0] * 6, [0] * 7, [math.nan] * 7):
            with self.assertRaises(ValueError):
                pose_error(pose, [0, 0, 0, 0, 0, 0, 1])

    def test_exact_official_asset_is_bundled_with_license(self):
        assets = resources.files("rollio_device_piper.assets")
        digest = hashlib.sha256(assets.joinpath("piper_no_gripper_description.urdf").read_bytes())
        self.assertEqual(
            digest.hexdigest(), "555f61b6d6ec6950d87269798b3f34552387fcf8c31234660827f5c6743a9c66"
        )
        self.assertIn("MIT License", assets.joinpath("PIPER_ROS_LICENSE").read_text())


@unittest.skipUnless(HAS_PIN, "requires Pinocchio (uv sync in robots/piper)")
class ModelTests(unittest.TestCase):
    def setUp(self):
        self.model = PiperModel()

    def test_distinct_tcp_instances_have_independent_frames_and_jacobians(self):
        import numpy as np
        import pinocchio as pin

        tcp_pose = rpy_pose7([0.02, -0.01, 0.17, 0.2, -0.3, 0.4])
        other = PiperModel(tcp_pose=tcp_pose)
        q = np.array([0.3, 0.8, -1.2, 0.4, -0.6, 0.7])
        before = self.model.end_effector_pose7(q)
        flange = PiperModel(with_gripper=False).forward_kinematics(q)
        tcp = other.forward_kinematics(q)
        relative = flange.actInv(tcp)
        np.testing.assert_allclose(relative.translation, tcp_pose[:3], atol=1e-12)
        np.testing.assert_allclose(
            relative.rotation,
            pin.Quaternion(tcp_pose[6], *tcp_pose[3:6]).toRotationMatrix(),
            atol=1e-12,
        )
        jac = other.frame_jacobian(q)
        for i, step in enumerate(np.eye(6) * 1e-7):
            moved = other.forward_kinematics(q + step)
            np.testing.assert_allclose(
                pin.log6(tcp.actInv(moved)).vector / 1e-7, jac[:, i], atol=2e-7
            )
        self.assertEqual(before, self.model.end_effector_pose7(q))

    def test_six_axis_zero_pose_matches_modern_sdk_reference(self):
        pose = PiperModel(with_gripper=False).end_effector_pose7([0.0] * 6)
        # Official SDK modern reference: 56.128 mm, 0, 213.266 mm, pitch 85 deg.
        reference = rpy_pose7([0.056128, 0, 0.213266, 0, math.radians(85), 0])
        position, angle = pose_error(pose, reference)
        self.assertLess(position, 0.0002)
        self.assertLess(angle, math.radians(0.02))
        self.assertEqual((self.model.model.nq, self.model.model.nv), (6, 6))

    def test_tcp_offset_in_rotated_flange_and_body_jacobian(self):
        import numpy as np
        import pinocchio as pin

        flange = PiperModel(with_gripper=False)
        for q in (np.zeros(6), np.array([0.3, 0.8, -1.2, 0.4, -0.6, 0.7])):
            base = flange.forward_kinematics(q)
            tcp = self.model.forward_kinematics(q)
            np.testing.assert_allclose(base.actInv(tcp).translation, [0, 0, 0.133], atol=1e-12)
            np.testing.assert_allclose(tcp.rotation, base.rotation, atol=1e-12)
            jac = self.model.frame_jacobian(q)
            for i, step in enumerate(np.eye(6) * 1e-7):
                moved = self.model.forward_kinematics(q + step)
                np.testing.assert_allclose(
                    pin.log6(tcp.actInv(moved)).vector / 1e-7, jac[:, i], atol=1e-7
                )

    def test_first_joint_rotates_whole_pose_and_sixth_preserves_endpoint_position(self):
        q = [0.2, 0.4, -0.7, 0.1, 0.3, -0.2]
        before = self.model.forward_kinematics(q)
        original = before.copy()
        q[0] += 0.5
        after = self.model.forward_kinematics(q)
        x, y, z = original.translation
        expected = [math.cos(0.5) * x - math.sin(0.5) * y, math.sin(0.5) * x + math.cos(0.5) * y, z]
        self.assertLess(math.dist(after.translation, expected), 1e-12)
        self.assertLess(math.dist(before.translation, original.translation), 1e-12)
        q[5] += 0.4
        wrist = self.model.forward_kinematics(q)
        self.assertLess(math.dist(wrist.translation, after.translation), 1e-12)
        self.assertGreater(abs(float(wrist.rotation[0, 0] - after.rotation[0, 0])), 0.01)

    def test_invalid_dimensions_and_nonfinite_angles_rejected(self):
        for q in ([0] * 7, [math.nan] * 6):
            with self.assertRaises(ValueError):
                self.model.forward_kinematics(q)

    @unittest.skipUnless(HAS_SDK, "installed SDK required for independent model comparison")
    def test_many_poses_against_official_sdk_mdh_model(self):
        from piper_sdk.kinematics.piper_fk import C_PiperForwardKinematics

        flange = PiperModel(with_gripper=False)
        sdk = C_PiperForwardKinematics(dh_is_offset=1)
        rng = random.Random(372)
        ranges = [(-2.5, 2.5), (0.1, 3.0), (-2.9, -0.1), (-1.7, 1.7), (-1.2, 1.2), (-2.9, 2.9)]
        positions = [[0.0] * 6, [0, -0.03, 0.04, 0, 0.45, 0]]
        positions += [[rng.uniform(a, b) for a, b in ranges] for _ in range(200)]
        checked = 0
        for q in positions:
            xyzrpy = sdk.CalFK(q)[-1]
            # SDK's Euler conversion approximates pitch close to a singularity.
            if abs(math.cos(math.radians(xyzrpy[4]))) < 0.02:
                continue
            reference = rpy_pose7(
                [v * 0.001 for v in xyzrpy[:3]] + [math.radians(v) for v in xyzrpy[3:]]
            )
            position, angle = pose_error(flange.end_effector_pose7(q), reference)
            # Official URDF rounds origins/rotations and differs slightly from MDH.
            self.assertLess(position, 0.0002, q)
            self.assertLess(angle, math.radians(0.01), q)
            checked += 1
        self.assertGreater(checked, 190)
