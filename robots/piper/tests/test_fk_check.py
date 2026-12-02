import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from rollio_device_piper.backend import PositionFeedback
from rollio_device_piper.fk_check import check_fk, collect_comparison, compare_samples
from rollio_device_piper.kinematics_feedback import KinematicsSample


def sample(stamp, *, q=0.2, xyz=0.2, quaternion=(0, 0, 0, 1)):
    return KinematicsSample(
        PositionFeedback(stamp, (q, 0.3, -0.5, 0, 0, 0)),
        PositionFeedback(stamp, (xyz, 0, 0, *quaternion)),
        (stamp,) * 6,
    )


class FkCheckTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.model = SimpleNamespace(end_effector_pose7=lambda q: [q[0], 0, 0, 0, 0, 0, 1])

    def wait(self, duration):
        self.now += duration

    def test_stable_matching_samples_pass_without_enabling_or_targets(self):
        backend = Mock(spec=["snapshot"])
        backend.snapshot.side_effect = lambda: sample(self.now + 1000)
        result = collect_comparison(backend, self.model, clock=lambda: self.now, wait=self.wait)
        self.assertTrue(result["comparison_passed"])
        self.assertTrue(result["read_only"])
        self.assertEqual(len(result["samples"]), 3)
        self.assertGreaterEqual(self.now, 0.2)

    def test_repeated_frames_do_not_count_as_three_samples(self):
        backend = Mock(spec=["snapshot"])
        backend.snapshot.return_value = sample(1000)
        with self.assertRaisesRegex(RuntimeError, "timed out"):
            collect_comparison(
                backend, self.model, timeout_s=0.5, clock=lambda: self.now, wait=self.wait
            )

    def test_position_rotation_or_observed_motion_fail_comparison(self):
        cases = [
            [sample(1000 + i, xyz=0.21) for i in range(3)],
            [sample(1000 + i, quaternion=(0, 0, math.sin(0.1), math.cos(0.1))) for i in range(3)],
            [sample(1000 + i, q=0.2 + i * 0.002, xyz=0.2 + i * 0.002) for i in range(3)],
        ]
        for samples in cases:
            result = compare_samples(samples, self.model)
            self.assertFalse(result["comparison_passed"])
        self.assertFalse(result["stationary"])

    def test_dependency_failure_does_not_open_can_and_check_always_closes(self):
        with (
            patch("rollio_device_piper.fk_check.PiperModel", side_effect=RuntimeError("no model")),
            patch("rollio_device_piper.fk_check.KinematicsBackend.connect") as connect,
        ):
            with self.assertRaisesRegex(RuntimeError, "no model"):
                check_fk("fake_can")
            connect.assert_not_called()
        backend = Mock(spec=["close"])
        with (
            patch("rollio_device_piper.fk_check.PiperModel", return_value=self.model),
            patch("rollio_device_piper.fk_check.KinematicsBackend.connect", return_value=backend),
            patch(
                "rollio_device_piper.fk_check.collect_comparison",
                side_effect=RuntimeError("timeout"),
            ),
            self.assertRaisesRegex(RuntimeError, "timeout"),
        ):
            check_fk("fake_can")
        backend.close.assert_called_once_with()

    def test_invalid_timeout_rejected_before_opening_can(self):
        for timeout in [0, 0.1, 31, math.nan, math.inf]:
            with patch("rollio_device_piper.fk_check.KinematicsBackend.connect") as connect:
                with self.assertRaises(ValueError):
                    check_fk("fake_can", timeout_s=timeout)
                connect.assert_not_called()
