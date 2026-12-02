import contextlib
import importlib.util
import io
import json
import subprocess
import sys
import unittest
from unittest.mock import patch

from rollio_device_piper.cli import main
from rollio_device_piper.query import build_device_query_response


class FkCliTests(unittest.TestCase):
    def test_invalid_offline_joints_fail_before_model_loading(self):
        output, error = io.StringIO(), io.StringIO()
        with (
            contextlib.redirect_stdout(output),
            contextlib.redirect_stderr(error),
            patch("rollio_device_piper.kinematics.PiperModel") as model,
        ):
            result = main(["fk", "--joints-rad", "nan", "0", "0", "0", "0", "0"])
        self.assertEqual(result, 1)
        self.assertIn("finite", error.getvalue())
        model.assert_not_called()

    def test_check_fk_nonmatching_result_is_json_with_nonzero_exit(self):
        output = io.StringIO()
        with (
            patch(
                "rollio_device_piper.fk_check.check_fk", return_value={"comparison_passed": False}
            ) as check,
            contextlib.redirect_stdout(output),
        ):
            result = main(["check-fk", "fake_can", "--timeout-ms", "4000"])
        self.assertEqual(result, 1)
        self.assertFalse(json.loads(output.getvalue())["comparison_passed"])
        check.assert_called_once_with("fake_can", timeout_s=4.0)

    @unittest.skipUnless(importlib.util.find_spec("pinocchio"), "offline FK requires Pinocchio")
    def test_offline_command_needs_no_sdk_and_outputs_si_pose7(self):
        # Isolate sys.modules in a child process: patch.dict would also unload
        # newly imported native numpy/Pinocchio modules when restoring the dict.
        result = subprocess.run(
            [
                sys.executable,
                "-c",
                "import sys; sys.modules['piper_sdk'] = None; "
                "from rollio_device_piper.cli import main; "
                "raise SystemExit(main(['fk', '--joints-rad', '0', '0', '0', '0', '0', '0']))",
            ],
            capture_output=True,
            text=True,
            timeout=10,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        parsed = json.loads(result.stdout)
        self.assertEqual(parsed["translation_unit"], "m")
        self.assertEqual(parsed["quaternion_order"], "xyzw")
        self.assertEqual(len(parsed["pose7"]), 7)
        self.assertEqual(parsed["end_frame"], "piper_gripper_tcp")
        self.assertAlmostEqual(parsed["pose7"][0], 0.05614247 + 0.133 * 0.9962, places=4)

    def test_query_advertises_opt_in_ik_and_gripper_position_commands(self):
        arm, gripper = build_device_query_response("can0")["devices"][0]["channels"]
        self.assertTrue(arm["supports_fk"])
        self.assertTrue(arm["supports_ik"])
        self.assertEqual(arm["supported_states"], ["joint_position", "end_effector_pose"])
        self.assertEqual(arm["supported_commands"], ["joint_position", "end_pose"])
        self.assertEqual(arm["modes"], ["disabled", "command-following"])
        self.assertEqual(arm["default_control_frequency_hz"], 200)
        self.assertEqual(gripper["supported_commands"], ["parallel_position"])
        self.assertFalse(gripper["supports_fk"])
