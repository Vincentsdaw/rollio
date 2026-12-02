import contextlib
import copy
import io
import json
import math
import signal
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from rollio_device_piper.backend import MotionFeedback
from rollio_device_piper.cli import main
from rollio_device_piper.controllers import MoveJController
from rollio_device_piper.joint_control import move_joints
from rollio_device_piper.motion import JointLimits, JointTrajectory, MotionError
from test_motion import device_report


class FakeStop:
    def __init__(self):
        self.now = 0.0
        self.stopped = False
        self.on_wait = lambda: None

    def is_set(self):
        return self.stopped

    def wait(self, duration):
        self.now += duration
        self.on_wait()


class FakeBackend:
    def __init__(self):
        self.positions = (0.0,) * 6
        self.enabled = (True,) * 6
        self.can_mode = True
        self.at_rest = True
        self.in_motion = False
        self.calls = []
        self.follows = True
        self.error = None
        self.piper = object()

    def read(self):
        if self.error:
            raise RuntimeError(self.error)
        return MotionFeedback(self.positions, self.enabled, self.can_mode, self.at_rest)

    def send(self, values):
        self.in_motion = True
        self.calls.append(("send", tuple(values)))
        if self.follows:
            self.positions = tuple(values)

    def select_mode(self):
        self.calls.append(("mode",))
        self.can_mode = True

    def enable(self):
        self.calls.append(("enable",))
        self.enabled = (True,) * 6

    def request_stop(self):
        self.calls.append(("stop",))

    def close(self):
        self.calls.append(("close",))


class JointControlTests(unittest.TestCase):
    def setUp(self):
        self.backend = FakeBackend()
        self.stop = FakeStop()
        self.limits = JointLimits.from_report(device_report(), "can0")
        self.plan = JointTrajectory.plan(self.limits, [0] * 6, [math.radians(1)] * 6)

    def run_plan(self, **kwargs):
        controller = MoveJController(self.backend, clock=lambda: self.stop.now)
        return controller.run(self.plan, self.stop, **kwargs)

    def test_nero_startup_then_nonzero_measured_start_without_homing(self):
        self.backend.positions = (0.1, -0.2, 0.3, -0.4, 0.5, -0.6)
        self.backend.enabled = (False,) * 6
        target = list(self.backend.positions)
        target[5] += math.radians(1)
        self.plan = JointTrajectory.plan(self.limits, self.backend.positions, target)
        self.run_plan(allow_enable=True)
        self.assertEqual(
            self.backend.calls[:3], [("enable",), ("mode",), ("send", self.plan.start)]
        )
        self.assertFalse(any(c == ("send", (0.0,) * 6) for c in self.backend.calls))

    def test_outside_feedback_does_not_abort_but_all_sent_targets_are_bounded(self):
        self.backend.positions = (-2.01,) * 6
        self.run_plan(allow_enable=True)
        for call in self.backend.calls:
            if call[0] == "send":
                self.limits.check(call[1])
        self.assertNotIn(("stop",), self.backend.calls)

    def test_executes_profile_and_waits_for_actual_arrival(self):
        final = self.run_plan()
        self.assertEqual(final, self.plan.target)
        self.assertEqual(self.backend.calls[0], ("mode",))
        self.assertEqual(self.backend.calls[1], ("send", self.plan.start))
        self.assertNotIn(("enable",), self.backend.calls)
        self.assertGreaterEqual(self.stop.now, 3.3)

    def test_enable_is_explicit_and_nero_order_is_used(self):
        self.backend.enabled = (False,) * 6
        with self.assertRaisesRegex(MotionError, "--enable"):
            self.run_plan()
        self.assertEqual(self.backend.calls, [])
        self.run_plan(allow_enable=True)
        self.assertEqual(
            self.backend.calls[:3], [("enable",), ("mode",), ("send", self.plan.start)]
        )

    def test_measured_startup_drift_does_not_add_a_stop_gate(self):
        def move_during_startup_only():
            if not self.backend.in_motion:
                self.backend.positions = (0.02,) * 6

        self.stop.on_wait = move_during_startup_only
        self.assertEqual(self.run_plan(), self.plan.target)
        self.assertNotIn(("stop",), self.backend.calls)

    def test_position_tolerance_alone_does_not_claim_arrival_while_moving(self):
        self.stop.on_wait = lambda: setattr(self.backend, "at_rest", False)
        with self.assertRaisesRegex(MotionError, "not reached"):
            self.run_plan()

    def test_enable_without_ack_times_out(self):
        self.backend.enabled = (False,) * 6
        with (
            patch.object(self.backend, "enable"),
            self.assertRaisesRegex(MotionError, "within 2 seconds.*stop requested"),
        ):
            self.run_plan(allow_enable=True)
        self.assertFalse(any(c[0] == "send" for c in self.backend.calls))

    def test_enabled_arm_in_another_mode_can_start_without_standby(self):
        self.backend.can_mode = False
        self.run_plan()
        self.assertEqual(self.backend.calls[:2], [("mode",), ("send", self.plan.start)])

    def test_partial_enable_can_be_completed_in_software(self):
        self.backend.enabled = (True, False, True, True, True, True)
        self.run_plan(allow_enable=True)
        self.assertEqual(self.backend.calls[:2], [("enable",), ("mode",)])

    def test_changed_start_uses_command_increment_clamp_instead_of_drift_gate(self):
        self.backend.positions = (0.02,) * 6
        self.assertEqual(self.run_plan(), self.plan.target)
        self.assertNotIn(("stop",), self.backend.calls)

    def test_feedback_loss_stops_without_sending_a_fabricated_hold(self):
        self.stop.on_wait = lambda: (
            setattr(self.backend, "error", "stale feedback") if self.backend.in_motion else None
        )
        with self.assertRaisesRegex(RuntimeError, "stale"):
            self.run_plan()
        self.assertEqual(len([c for c in self.backend.calls if c[0] == "send"]), 2)

    def test_feedback_lag_is_not_a_2_degree_stop_but_arrival_still_required(self):
        self.backend.follows = False
        self.backend.positions = (0.05,) * 6
        with self.assertRaisesRegex(MotionError, "not reached"):
            self.run_plan()
        self.assertGreater(self.stop.now, 3.0)

    def test_mode_or_enable_loss_stops_without_hold(self):
        for attribute, value in [("enabled", (False,) * 6), ("can_mode", False)]:
            self.backend = FakeBackend()
            self.stop = FakeStop()
            self.stop.on_wait = lambda attribute=attribute, value=value: (
                setattr(self.backend, attribute, value) if self.backend.in_motion else None
            )
            with self.assertRaisesRegex(MotionError, "mode changed"):
                self.run_plan()
            self.assertEqual(len([c for c in self.backend.calls if c[0] == "send"]), 2)

    def test_nonfollowing_arm_times_out_instead_of_reporting_success(self):
        self.backend.follows = False
        with self.assertRaisesRegex(MotionError, "not reached"):
            self.run_plan()

    def test_loop_stall_is_not_caught_up_by_large_target_jump(self):
        def stall():
            if self.backend.in_motion:
                self.stop.now += 0.2

        self.stop.on_wait = stall
        with self.assertRaisesRegex(MotionError, "loop stalled"):
            self.run_plan()
        self.assertEqual(self.backend.calls[-1], ("send", self.plan.start))

    def test_signal_cancellation_never_disables_motors(self):
        self.stop.on_wait = lambda: (
            setattr(self.stop, "stopped", True) if self.backend.in_motion else None
        )
        with self.assertRaisesRegex(MotionError, "cancelled"):
            self.run_plan()
        self.assertTrue(all(self.backend.enabled))
        self.assertEqual(self.backend.calls[-1], ("send", self.plan.start))


class MotionEntryTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "report.json"
        self.report = device_report()
        self.path.write_text(json.dumps(self.report))
        self.backend = FakeBackend()
        connect = patch(
            "rollio_device_piper.joint_control.JointMotionBackend.connect",
            return_value=self.backend,
        )
        inspect = patch(
            "rollio_device_piper.joint_control.collect_device_info", return_value=self.report
        )
        self.connect, self.inspect = connect.start(), inspect.start()
        self.addCleanup(connect.stop)
        self.addCleanup(inspect.stop)

    def test_preview_requeries_limits_and_never_sends_or_enables(self):
        result = move_joints("can0", self.path, offset_deg=[0, 0, 0, 0, 0, 1])
        self.assertFalse(result["executed"])
        self.assertEqual(result["target_host_hz"], 200)
        self.assertEqual(result["controller"], "js")
        self.assertEqual(self.backend.calls, [("close",)])
        self.inspect.assert_called_once()
        self.assertAlmostEqual(result["target_rad"][5], math.radians(1))

    def test_missing_live_parameter_retries_once_before_any_motion(self):
        incomplete = copy.deepcopy(self.report)
        incomplete["joints"][2]["acceleration"] = None
        incomplete["issues"] = ["joint 3: acceleration response missing"]
        self.inspect.side_effect = [incomplete, self.report]
        result = move_joints("can0", self.path, offset_deg=[0, 0, 0, 0, 0, 1])
        self.assertFalse(result["executed"])
        self.assertEqual(self.inspect.call_count, 2)
        self.assertEqual(self.backend.calls, [("close",)])

    def test_persistent_missing_parameter_reports_joint_and_stops_without_motion(self):
        incomplete = copy.deepcopy(self.report)
        incomplete["joints"][2]["acceleration"] = None
        incomplete["issues"] = ["joint 3: acceleration response missing"]
        self.inspect.return_value = incomplete
        with self.assertRaisesRegex(MotionError, "joint 3: acceleration response missing"):
            move_joints("can0", self.path, target_rad=[0] * 6, execute=True, enable=True)
        self.assertEqual(self.inspect.call_count, 2)
        self.assertEqual(self.backend.calls, [("close",)])

    def test_firmware_or_limit_change_rejected_before_any_motion(self):
        changed = copy.deepcopy(self.report)
        changed["joints"][0]["angle_speed"]["max_position_rad"] = 1.0
        self.inspect.return_value = changed
        with self.assertRaisesRegex(MotionError, "differ"):
            move_joints("can0", self.path, target_rad=[0] * 6, execute=True, enable=True)
        self.assertEqual(self.backend.calls, [("close",)])

    def test_bad_saved_report_or_arguments_rejected_before_can(self):
        for kwargs in [
            {"offset_deg": [0] * 5},
            {"target_rad": [float("nan")] * 6},
            {"target_rad": [0] * 6, "enable": True},
        ]:
            with self.assertRaises(MotionError):
                move_joints("can0", self.path, **kwargs)
        self.path.write_text("{}")
        with self.assertRaises(MotionError):
            move_joints("can0", self.path, target_rad=[0] * 6)
        self.connect.assert_not_called()

    def test_execute_delegates_and_restores_signal_handlers(self):
        original = signal.getsignal(signal.SIGINT)
        with patch(
            "rollio_device_piper.joint_control.execute_trajectory", return_value=(0,) * 6
        ) as execute:
            result = move_joints("can0", self.path, target_rad=[0] * 6, execute=True, enable=True)
        self.assertTrue(result["executed"])
        self.assertTrue(execute.call_args.kwargs["allow_enable"])
        self.assertEqual(execute.call_args.kwargs["frequency_hz"], 200)
        self.assertEqual(execute.call_args.kwargs["controller_mode"], "js")
        self.assertEqual(signal.getsignal(signal.SIGINT), original)
        self.assertEqual(self.backend.calls, [("close",)])

    def test_cli_preview_json_and_missing_report_error(self):
        stdout = io.StringIO()
        with contextlib.redirect_stdout(stdout):
            code = main(
                [
                    "move-joints",
                    "can0",
                    "--limits-report",
                    str(self.path),
                    "--offset-deg",
                    "0",
                    "0",
                    "0",
                    "0",
                    "0",
                    "1",
                ]
            )
        self.assertEqual(code, 0)
        self.assertFalse(json.loads(stdout.getvalue())["executed"])
        self.assertEqual(json.loads(stdout.getvalue())["target_host_hz"], 200)
        self.assertEqual(json.loads(stdout.getvalue())["controller"], "js")
        with contextlib.redirect_stdout(io.StringIO()) as override:
            code = main(
                [
                    "move-joints",
                    "can0",
                    "--limits-report",
                    str(self.path),
                    "--offset-deg",
                    "0",
                    "0",
                    "0",
                    "0",
                    "0",
                    "1",
                    "--controller",
                    "move_j",
                ]
            )
        self.assertEqual(code, 0)
        self.assertEqual(json.loads(override.getvalue())["controller"], "move_j")
        self.path.unlink()
        stderr = io.StringIO()
        with contextlib.redirect_stderr(stderr):
            code = main(
                [
                    "move-joints",
                    "can0",
                    "--limits-report",
                    str(self.path),
                    "--target-rad",
                    *["0"] * 6,
                ]
            )
        self.assertEqual(code, 1)
        self.assertNotIn("Traceback", stderr.getvalue())
