import contextlib
import copy
import io
import json
import math
import signal
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock, patch

from rollio_device_piper.backend import JointMotionBackend
from rollio_device_piper.cli import main
from rollio_device_piper.controllers import MoveJController
from rollio_device_piper.joint_control import enter_limits
from rollio_device_piper.motion import JointLimits, JointTrajectory, LimitEntryPlan, MotionError
from test_joint_control import FakeBackend, FakeStop
from test_motion import device_report

START = tuple(math.radians(q) for q in (-4.014, -1.841, 2.460, 1.325, 25.918, 0))


def entry_report():
    report = device_report()
    report["joints"][1]["angle_speed"]["min_position_rad"] = 0
    report["joints"][2]["angle_speed"]["max_position_rad"] = 0
    return report


class EntryBackend(FakeBackend):
    def __init__(self):
        super().__init__()
        self.positions = START
        self.follows = False
        self.pending_target = None

    def select_mode(self, *, speed_percent=10):
        self.calls.append(("mode", speed_percent))
        self.can_mode = True

    def send(self, values):
        super().send(values)
        self.pending_target = tuple(values)
        self.at_rest = False

    def advance(self):
        if self.pending_target is None:
            return
        self.positions = tuple(
            q + max(-0.002, min(0.002, target - q))
            for q, target in zip(self.positions, self.pending_target, strict=True)
        )
        self.at_rest = self.positions == self.pending_target


class LimitEntryPlanTests(unittest.TestCase):
    def setUp(self):
        self.limits = JointLimits.from_report(entry_report(), "can0")

    def test_field_pose_kept_as_measurement_and_only_two_targets_changed(self):
        plan = LimitEntryPlan.plan(self.limits, START)
        self.assertEqual(plan.start, START)
        self.assertEqual(plan.corrected_joints, (2, 3))
        self.assertAlmostEqual(math.degrees(plan.target[1]), 0.5)
        self.assertAlmostEqual(math.degrees(plan.target[2]), -0.5)
        for i in (0, 3, 4, 5):
            self.assertAlmostEqual(plan.target[i], START[i])
        self.limits.check(plan.target)
        preview = plan.describe()
        self.assertEqual(preview["planning"], "firmware_MOVE_J_fixed_target")
        self.assertNotIn("duration_s", preview)
        self.assertNotIn("peak_target_velocity_rad_s", preview)
        self.assertEqual(preview["speed_percent"], 1)
        self.assertAlmostEqual(preview["delta_deg"][1], 2.341)
        self.assertAlmostEqual(preview["delta_deg"][2], -2.960)

    def test_general_trajectory_accepts_outside_start_but_bounds_commands(self):
        plan = LimitEntryPlan.plan(self.limits, START)
        trajectory = JointTrajectory.plan(self.limits, START, plan.target)
        for t in (0, 0.5, 1, 2, 3):
            self.limits.check(trajectory.sample(t))

    def test_large_entry_has_no_5_degree_cap_but_invalid_measurement_is_rejected(self):
        start = list(START)
        start[1] = math.radians(-5)
        plan = LimitEntryPlan.plan(self.limits, start)
        self.assertAlmostEqual(math.degrees(plan.target[1] - plan.start[1]), 5.5)
        for values in ([0] * 5, [float("nan")] * 6, [True] * 6):
            with self.subTest(values=values), self.assertRaises(MotionError):
                LimitEntryPlan.plan(self.limits, values)
        with self.assertRaisesRegex(MotionError, "inside command limits"):
            LimitEntryPlan.plan(self.limits, [0] * 6)

    def test_narrow_limits_use_a_smaller_interior_margin(self):
        report = entry_report()
        report["joints"][1]["angle_speed"]["max_position_rad"] = math.radians(0.4)
        limits = JointLimits.from_report(report, "can0")
        plan = LimitEntryPlan.plan(limits, START)
        self.assertAlmostEqual(math.degrees(plan.target[1]), 0.1)
        limits.check(plan.target)

    def test_timeout_validation_and_feedback_have_no_invented_corridor(self):
        for timeout in (0, 0.5, 31, True, float("inf"), float("nan")):
            with self.subTest(timeout=timeout), self.assertRaises(MotionError):
                LimitEntryPlan.plan(self.limits, START, timeout)
        plan = LimitEntryPlan.plan(self.limits, START)
        plan.check_feedback(START)
        plan.check_feedback(plan.target)
        outward = list(START)
        outward[1] -= math.radians(0.3)
        self.assertEqual(plan.check_feedback(outward), tuple(outward))
        moved_j5 = list(START)
        moved_j5[4] += math.radians(0.6)
        self.assertEqual(plan.check_feedback(moved_j5), tuple(moved_j5))

    def test_backend_sends_one_percent_mode_with_no_position_write(self):
        piper = Mock(spec=["MotionCtrl_2"])
        JointMotionBackend(piper, None).select_mode(speed_percent=1)
        piper.MotionCtrl_2.assert_called_once_with(
            ctrl_mode=1, move_mode=1, move_spd_rate_ctrl=1, is_mit_mode=0
        )

    def test_unchanged_joints_cannot_use_the_outside_feedback_exception(self):
        report = entry_report()
        report["joints"][5]["angle_speed"]["min_position_rad"] = math.radians(-90)
        limits = JointLimits.from_report(report, "can0")
        start = list(START)
        start[5] = limits.minimum[5]
        plan = LimitEntryPlan.plan(limits, start)
        feedback = list(start)
        feedback[5] -= math.radians(0.01)
        with self.assertRaisesRegex(MotionError, "joint 6.*left command limits"):
            plan.check_feedback(feedback)


class LimitEntryControllerTests(unittest.TestCase):
    def setUp(self):
        self.backend = EntryBackend()
        self.stop = FakeStop()
        self.stop.on_wait = self.backend.advance
        self.limits = JointLimits.from_report(entry_report(), "can0")
        self.plan = LimitEntryPlan.plan(self.limits, START, timeout_s=2)

    def run_entry(self):
        return MoveJController(self.backend, clock=lambda: self.stop.now).enter_limits(
            self.plan, self.stop
        )

    def assert_valid_targets_only(self):
        sent = [call[1] for call in self.backend.calls if call[0] == "send"]
        self.assertTrue(sent)
        for target in sent:
            self.limits.check(target)
            self.assertEqual(target, self.plan.target)
            self.assertNotEqual(target, START)
        self.assertNotIn(("enable",), self.backend.calls)

    def test_enters_limits_without_echoing_outside_feedback_or_homing(self):
        final = self.run_entry()
        self.assertEqual(final, self.plan.target)
        self.assertEqual(self.backend.calls[0], ("mode", 1))
        self.assert_valid_targets_only()
        self.assertNotIn(("stop",), self.backend.calls)
        self.assertGreater(self.stop.now, 0.5)
        self.assertEqual(self.backend.calls[-1], ("send", self.plan.target))

    def test_already_enabled_can_mode_required_before_writes(self):
        for attribute, value in (
            ("enabled", (False,) * 6),
            ("can_mode", False),
        ):
            self.backend = EntryBackend()
            self.stop = FakeStop()
            setattr(self.backend, attribute, value)
            with self.subTest(attribute=attribute), self.assertRaises(MotionError):
                self.run_entry()
            self.assertEqual(self.backend.calls, [])

    def test_start_change_does_not_add_a_01_degree_gate(self):
        self.backend.positions = tuple(q + math.radians(0.15) for q in START)
        self.assertEqual(self.run_entry(), self.plan.target)
        self.assert_valid_targets_only()

    def test_invalid_public_plan_target_rejected_before_writes(self):
        self.plan = replace(self.plan, target=START)
        with self.assertRaisesRegex(MotionError, "limit-entry target"):
            self.run_entry()
        self.assertEqual(self.backend.calls, [])

    def test_timeout_stops_without_sending_a_clipped_or_outside_hold(self):
        self.stop.on_wait = lambda: None
        with self.assertRaisesRegex(MotionError, "not reached.*stop requested"):
            self.run_entry()
        self.assertEqual(self.backend.calls[-1], ("stop",))
        self.assert_valid_targets_only()

    def test_inside_limits_is_required_even_when_close_to_boundary_target(self):
        target = list(self.plan.target)
        target[1] = 0
        self.plan = replace(self.plan, target=tuple(target))

        def close_but_outside():
            if self.backend.pending_target is not None:
                positions = list(self.plan.target)
                positions[1] = math.radians(-0.05)
                self.backend.positions = tuple(positions)
                self.backend.at_rest = True

        self.stop.on_wait = close_but_outside
        with self.assertRaisesRegex(MotionError, "not reached.*stop requested"):
            self.run_entry()

    def test_target_reached_flag_is_required_for_arrival(self):
        def advance_without_arrival():
            self.backend.advance()
            self.backend.at_rest = False

        self.stop.on_wait = advance_without_arrival
        with self.assertRaisesRegex(MotionError, "not reached.*stop requested"):
            self.run_entry()

    def test_temporary_reversal_is_not_an_extra_025_degree_stop(self):
        step = 0

        def reverse():
            nonlocal step
            if self.backend.pending_target is None:
                return
            step += 1
            if step <= 2:
                positions = list(START)
                positions[1] += math.radians(0.6 if step == 1 else 0.3)
                self.backend.positions = tuple(positions)
            else:
                self.backend.advance()

        self.stop.on_wait = reverse
        self.assertEqual(self.run_entry(), self.plan.target)
        self.assertNotIn(("stop",), self.backend.calls)
        self.assert_valid_targets_only()

    def test_feedback_loss_mode_loss_or_enable_loss_requests_stop(self):
        for attribute, value in (
            ("error", "stale feedback"),
            ("can_mode", False),
            ("enabled", (False,) * 6),
        ):
            self.backend = EntryBackend()
            self.stop = FakeStop()

            def fail(a=attribute, v=value):
                if self.backend.pending_target is not None:
                    setattr(self.backend, a, v)

            self.stop.on_wait = fail
            with (
                self.subTest(attribute=attribute),
                self.assertRaisesRegex(MotionError, "stop requested"),
            ):
                self.run_entry()
            self.assertEqual(self.backend.calls[-1], ("stop",))
            self.assert_valid_targets_only()

    def test_cancellation_before_writes_and_after_first_target(self):
        self.stop.stopped = True
        with self.assertRaisesRegex(MotionError, "cancelled"):
            self.run_entry()
        self.assertEqual(self.backend.calls, [])
        self.stop.stopped = False
        self.stop.on_wait = lambda: setattr(
            self.stop, "stopped", self.backend.pending_target is not None
        )
        with self.assertRaisesRegex(MotionError, "cancelled.*stop requested"):
            self.run_entry()
        self.assertEqual(self.backend.calls[-1], ("stop",))
        self.assertTrue(all(self.backend.enabled))

    def test_loop_stall_requests_stop_without_catching_up(self):
        def stall():
            if self.backend.pending_target is not None:
                self.stop.now += 0.2

        self.stop.on_wait = stall
        with self.assertRaisesRegex(MotionError, "loop stalled.*stop requested"):
            self.run_entry()

    def test_stop_failure_is_reported(self):
        self.stop.on_wait = lambda: None
        with (
            patch.object(self.backend, "request_stop", side_effect=OSError("CAN unavailable")),
            self.assertRaisesRegex(MotionError, "stop request failed.*CAN unavailable"),
        ):
            self.run_entry()


class LimitEntryCommandTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "report.json"
        self.report = entry_report()
        self.path.write_text(json.dumps(self.report))
        self.backend = EntryBackend()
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

    def test_preview_requeries_parameters_and_sends_no_mode_or_position(self):
        result = enter_limits("can0", self.path)
        self.assertFalse(result["executed"])
        self.assertTrue(result["ready"])
        self.assertEqual(result["corrected_joints"], (2, 3))
        self.assertEqual(self.backend.calls, [("close",)])
        self.inspect.assert_called_once()

    def test_execute_delegates_plan_and_restores_signal_handlers(self):
        previous = signal.getsignal(signal.SIGINT)
        target = LimitEntryPlan.plan(JointLimits.from_report(self.report, "can0"), START).target
        with patch.object(MoveJController, "enter_limits", return_value=target) as execute:
            result = enter_limits("can0", self.path, timeout_s=5, execute=True)
        self.assertTrue(result["executed"])
        self.assertEqual(result["final_feedback_rad"], target)
        self.assertEqual(execute.call_args.args[0].timeout_s, 5)
        self.assertEqual(signal.getsignal(signal.SIGINT), previous)
        self.assertEqual(self.backend.calls, [("close",)])

    def test_preview_can_report_disabled_state_but_execute_will_not_enable(self):
        self.backend.enabled = (False,) * 6
        self.backend.can_mode = False
        result = enter_limits("can0", self.path)
        self.assertFalse(result["ready"])
        self.assertEqual(len(result["readiness_issues"]), 2)
        with self.assertRaisesRegex(MotionError, "limit entry blocked"):
            enter_limits("can0", self.path, execute=True)
        self.assertEqual(self.backend.calls, [("close",), ("close",)])

    def test_live_report_change_and_controller_failure_both_close_connection(self):
        previous = signal.getsignal(signal.SIGINT)
        changed = copy.deepcopy(self.report)
        changed["joints"][0]["angle_speed"]["max_position_rad"] = 1
        self.inspect.return_value = changed
        with self.assertRaisesRegex(MotionError, "differ"):
            enter_limits("can0", self.path, execute=True)
        self.assertEqual(self.backend.calls, [("close",)])
        self.inspect.return_value = self.report
        with (
            patch.object(MoveJController, "enter_limits", side_effect=RuntimeError("failed")),
            self.assertRaisesRegex(RuntimeError, "failed"),
        ):
            enter_limits("can0", self.path, execute=True)
        self.assertEqual(self.backend.calls, [("close",), ("close",)])
        self.assertEqual(signal.getsignal(signal.SIGINT), previous)

    def test_invalid_timeout_or_saved_report_rejected_before_can(self):
        for timeout in (0, 31, float("nan"), True):
            with self.subTest(timeout=timeout), self.assertRaises(MotionError):
                enter_limits("can0", self.path, timeout_s=timeout)
        self.path.write_text("{}")
        with self.assertRaises(MotionError):
            enter_limits("can0", self.path)
        self.connect.assert_not_called()

    def test_cli_preview_json_and_missing_report_error(self):
        stdout = io.StringIO()
        with contextlib.redirect_stdout(stdout):
            code = main(["enter-limits", "can0", "--limits-report", str(self.path)])
        self.assertEqual(code, 0)
        result = json.loads(stdout.getvalue())
        self.assertFalse(result["executed"])
        self.assertEqual(result["corrected_joints"], [2, 3])
        self.assertEqual(self.backend.calls, [("close",)])
        self.path.unlink()
        stderr = io.StringIO()
        with contextlib.redirect_stderr(stderr):
            code = main(["enter-limits", "can0", "--limits-report", str(self.path), "--execute"])
        self.assertEqual(code, 1)
        self.assertNotIn("Traceback", stderr.getvalue())
