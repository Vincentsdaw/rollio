import contextlib
import io
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from rollio_device_piper.cli import main
from rollio_device_piper.inspection import collect_device_info, format_report, inspect_device


class InspectionTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        for name, replacement in [
            ("monotonic", lambda: self.now),
            ("time", lambda: 1000 + self.now),
            ("sleep", self.sleep),
        ]:
            patched = patch(f"rollio_device_piper.inspection.time.{name}", replacement)
            patched.start()
            self.addCleanup(patched.stop)
        self.piper = Mock(
            spec=[
                "ConnectPort",
                "DisconnectPort",
                "SearchPiperFirmwareVersion",
                "GetPiperFirmwareVersion",
                "SearchMotorMaxAngleSpdAccLimit",
                "GetCurrentMotorAngleLimitMaxVel",
                "GetCurrentMotorMaxAccLimit",
                "ArmParamEnquiryAndConfig",
                "GetGripperTeachingPendantParamFeedback",
            ]
        )
        self.piper.GetPiperFirmwareVersion.return_value = "S-V1.9-0"
        self.piper.SearchMotorMaxAngleSpdAccLimit.side_effect = self.respond_motor
        self.piper.ArmParamEnquiryAndConfig.side_effect = self.respond_gripper

    def sleep(self, duration):
        self.now += duration

    def respond_motor(self, number, content):
        if content == 1:
            self.piper.GetCurrentMotorAngleLimitMaxVel.return_value = SimpleNamespace(
                time_stamp=1000 + self.now,
                current_motor_angle_limit_max_vel=SimpleNamespace(
                    motor_num=number,
                    min_angle_limit=-1500,
                    max_angle_limit=1500,
                    max_joint_spd=300,
                ),
            )
        else:
            self.piper.GetCurrentMotorMaxAccLimit.return_value = SimpleNamespace(
                time_stamp=1000 + self.now,
                current_motor_max_acc_limit=SimpleNamespace(
                    joint_motor_num=number, max_joint_acc=5000
                ),
            )

    def respond_gripper(self, **kwargs):
        self.piper.GetGripperTeachingPendantParamFeedback.return_value = SimpleNamespace(
            time_stamp=1000 + self.now,
            arm_gripper_teaching_param_feedback=SimpleNamespace(
                max_range_config=100,
                teaching_range_per=100,
                teaching_friction=1,
            ),
        )

    def test_complete_report_preserves_raw_data_and_converts_units(self):
        report = collect_device_info(self.piper, "can0")
        self.assertTrue(report["complete"])
        self.assertTrue(report["v3_minimum_met"])
        self.assertEqual(report["firmware"], "S-V1.9-0")
        self.assertEqual(len(report["joints"]), 6)
        joint = report["joints"][0]
        self.assertAlmostEqual(joint["angle_speed"]["min_position_rad"], math.radians(-150))
        self.assertEqual(joint["angle_speed"]["max_velocity_rad_s"], 3.0)
        self.assertEqual(joint["acceleration"]["max_acceleration_rad_s2"], 5.0)
        self.assertEqual(joint["angle_speed"]["raw"]["max_joint_speed"], 300)
        self.assertEqual(report["gripper"]["max_stroke_m"], 0.1)
        self.assertIn("Report complete: True", format_report(report))
        json.dumps(report, allow_nan=False)

    def test_only_explicit_query_arguments_are_sent(self):
        collect_device_info(self.piper, "can0")
        calls = [call.args for call in self.piper.SearchMotorMaxAngleSpdAccLimit.call_args_list]
        self.assertEqual(calls, [(n, content) for n in range(1, 7) for content in (1, 2)])
        self.piper.ArmParamEnquiryAndConfig.assert_called_once_with(
            param_enquiry=4,
            param_setting=0,
            data_feedback_0x48x=0,
            end_load_param_setting_effective=0,
            set_end_load=3,
        )

    def test_lost_initial_query_is_retried_within_original_deadline(self):
        self.respond_motor(1, 1)
        self.respond_motor(1, 2)
        self.piper.GetCurrentMotorAngleLimitMaxVel.return_value.time_stamp = 999.0
        self.piper.GetCurrentMotorMaxAccLimit.return_value.time_stamp = 999.0
        requests = {}

        def drop_first(number, content):
            key = (number, content)
            requests[key] = requests.get(key, 0) + 1
            if requests[key] > 1:
                self.respond_motor(number, content)

        self.piper.SearchMotorMaxAngleSpdAccLimit.side_effect = drop_first
        report = collect_device_info(self.piper, "can0", timeout_s=3.0)
        self.assertTrue(report["complete"])
        self.assertEqual(set(requests.values()), {2})
        self.assertLessEqual(self.now, 3.0)

    def test_unknown_firmware_never_guesses_speed_unit(self):
        self.piper.GetPiperFirmwareVersion.return_value = -0x4AF
        report = collect_device_info(self.piper, "can0")
        self.assertFalse(report["complete"])
        self.assertIsNone(report["firmware"])
        self.assertIsNone(report["joints"][0]["angle_speed"]["max_velocity_rad_s"])

    def test_old_firmware_unit_and_v3_compatibility(self):
        self.piper.GetPiperFirmwareVersion.return_value = "S-V1.5-7"
        report = collect_device_info(self.piper, "can0")
        self.assertFalse(report["complete"])
        self.assertFalse(report["v3_minimum_met"])
        self.assertEqual(report["joints"][0]["angle_speed"]["max_velocity_rad_s"], 0.3)

    def test_wrong_joint_number_is_not_accepted(self):
        def wrong_motor(number, content):
            self.respond_motor(number, content)
            if content == 1:
                self.piper.GetCurrentMotorAngleLimitMaxVel.return_value.current_motor_angle_limit_max_vel.motor_num = 0

        self.piper.SearchMotorMaxAngleSpdAccLimit.side_effect = wrong_motor
        report = collect_device_info(self.piper, "can0")
        self.assertFalse(report["complete"])
        self.assertTrue(all(joint["angle_speed"] is None for joint in report["joints"]))

    def test_cached_response_from_before_query_is_rejected(self):
        def old_response(number, content):
            self.respond_motor(number, content)
            if content == 2:
                self.piper.GetCurrentMotorMaxAccLimit.return_value.time_stamp = 999.0

        self.piper.SearchMotorMaxAngleSpdAccLimit.side_effect = old_response
        report = collect_device_info(self.piper, "can0")
        self.assertFalse(report["complete"])
        self.assertIsNone(report["joints"][0]["acceleration"])

    def test_invalid_gripper_range_is_not_replaced_by_display_default(self):
        def invalid_gripper(**kwargs):
            self.respond_gripper(**kwargs)
            self.piper.GetGripperTeachingPendantParamFeedback.return_value.arm_gripper_teaching_param_feedback.max_range_config = 0

        self.piper.ArmParamEnquiryAndConfig.side_effect = invalid_gripper
        report = collect_device_info(self.piper, "can0")
        self.assertFalse(report["complete"])
        self.assertEqual(report["gripper"]["reported_max_stroke_mm"], 0)
        self.assertIsNone(report["gripper"]["max_stroke_m"])

    def test_invalid_timeout(self):
        for timeout in [0, -1, float("nan"), float("inf")]:
            with self.subTest(timeout=timeout), self.assertRaises(ValueError):
                collect_device_info(self.piper, "can0", timeout)

    def sdk_patch(self):
        return patch.dict(
            sys.modules,
            {"piper_sdk": SimpleNamespace(C_PiperInterface_V3=Mock(return_value=self.piper))},
        )

    def test_inspection_disconnects_and_keeps_partial_data_after_failure(self):
        self.piper.ArmParamEnquiryAndConfig.side_effect = RuntimeError("query failed")
        with self.sdk_patch():
            report = inspect_device("can0")
        self.assertFalse(report["complete"])
        self.assertEqual(report["firmware"], "S-V1.9-0")
        self.assertIsNotNone(report["joints"][0]["angle_speed"])
        self.assertIn("query failed", report["issues"][-1])
        self.piper.ConnectPort.assert_called_once_with(piper_init=False)
        self.piper.DisconnectPort.assert_called_once_with()

    def test_cli_outputs_clean_json_and_can_save_same_report(self):
        self.piper.ConnectPort.side_effect = lambda **_: print("SDK diagnostic")
        stdout, stderr = io.StringIO(), io.StringIO()
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "device-info.json"
            with (
                self.sdk_patch(),
                contextlib.redirect_stdout(stdout),
                contextlib.redirect_stderr(stderr),
            ):
                code = main(["inspect", "can0", "--json", "--output", str(output)])
            self.assertEqual(code, 0)
            report = json.loads(stdout.getvalue())
            self.assertEqual(report, json.loads(output.read_text()))
            self.assertIn("SDK diagnostic", stderr.getvalue())

    def test_cli_returns_nonzero_for_incomplete_report(self):
        self.piper.GetPiperFirmwareVersion.return_value = -0x4AF
        stdout = io.StringIO()
        with self.sdk_patch(), contextlib.redirect_stdout(stdout):
            code = main(["inspect", "can0", "--json"])
        self.assertEqual(code, 1)
        self.assertFalse(json.loads(stdout.getvalue())["complete"])
