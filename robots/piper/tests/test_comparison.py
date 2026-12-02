import copy
import json
import shlex
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from rollio_device_piper.comparison import comparison_plan
from rollio_device_piper.motion import JointLimits, JointTrajectory, MotionError
from test_motion import device_report


class ComparisonTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.report = self.root / "report.json"
        self.report.write_text(json.dumps(device_report()))
        limits = JointLimits.from_report(device_report(), "can0")
        plan = JointTrajectory.plan(limits, [0.1] * 6, [0.11] * 6)
        self.data = {
            "interface": "can0",
            "firmware": limits.firmware,
            "outcome": "completed",
            "target_host_hz": 200,
            "controller": "move_j",
            "trajectory": plan.describe(),
        }
        self.reference = self.root / "baseline.json"
        self.save()

    def save(self):
        self.reference.write_text(json.dumps(self.data))

    def test_same_absolute_endpoints_and_rate_with_explicit_separate_modes(self):
        with patch("rollio_device_piper.backend.JointMotionBackend.connect") as connect:
            result = comparison_plan(self.reference, self.report)
        connect.assert_not_called()
        self.assertTrue(result["offline"])
        self.assertFalse(result["commands_executed"])
        steps = [shlex.split(step["command"]) for step in result["steps"]]
        self.assertEqual(len(steps), 8)
        for args in steps:
            self.assertNotIn("--offset-deg", args)
            self.assertEqual(args[args.index("--frequency-hz") + 1], "200")
        for i, args in enumerate(steps):
            expected = (
                result["historical_start_rad"] if i % 4 < 2 else result["absolute_target_rad"]
            )
            index = args.index("--target-rad") + 1
            self.assertEqual(tuple(map(float, args[index : index + 6])), expected)
        self.assertEqual(steps[3][steps[3].index("--controller") + 1], "move_j")
        self.assertEqual(steps[7][steps[7].index("--controller") + 1], "js")
        self.assertNotIn("--execute", steps[6])
        self.assertIn("--execute", steps[7])

    def test_mismatched_reference_and_invalid_goals_are_rejected(self):
        original = copy.deepcopy(self.data)
        for key, value in (
            ("firmware", "S-V1.8-8"),
            ("interface", "can1"),
            ("interface", None),
            ("controller", "js"),
            ("outcome", "failed"),
            ("target_host_hz", 50),
            ("trajectory", {"start_rad": [0] * 6, "target_rad": [3] * 6, "duration_s": 3}),
        ):
            self.data = {**original, key: value}
            self.save()
            with self.subTest(key=key, value=value), self.assertRaises(MotionError):
                comparison_plan(self.reference, self.report)

    def test_legacy_missing_controller_metadata_is_visible(self):
        del self.data["controller"]
        self.save()
        result = comparison_plan(self.reference, self.report)
        self.assertFalse(result["reference_controller_recorded"])
