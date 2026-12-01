import contextlib
import io
import json
import math
import signal
import unittest
from unittest.mock import Mock, patch

from rollio_device_piper.backend import JointMotionBackend, MotionFeedback
from rollio_device_piper.cli import main
from rollio_device_piper.motion import MotionError
from rollio_device_piper.startup import check_enable, run_enable_check
from test_joint_control import FakeStop


class EnableBackend:
    """No position, home, hardware-teach, disable or reset methods exist here."""

    def __init__(self):
        self.positions = (-0.094719, -0.033249, 0.040003, 0.273039, 0.440923, -0.391966)
        self.enabled = (False,) * 6
        self.ctrl_mode = 0
        self.mode_feed = 0
        self.at_rest = True
        self.error = None
        self.acknowledge = True
        self.mode_acknowledge = True
        self.calls = []

    def read(self):
        if self.error:
            raise RuntimeError(self.error)
        return MotionFeedback(
            self.positions,
            self.enabled,
            self.ctrl_mode == 1 and self.mode_feed == 1,
            self.at_rest,
            self.ctrl_mode == 0,
            self.ctrl_mode,
            self.mode_feed,
            0 if self.at_rest else 1,
        )

    def enable(self):
        self.calls.append("enable")
        if self.acknowledge:
            self.enabled = (True,) * 6

    def select_mode(self):
        self.calls.append("mode")
        if self.mode_acknowledge:
            self.ctrl_mode, self.mode_feed = 1, 1

    def request_stop(self):
        self.calls.append("stop")

    def close(self):
        self.calls.append("close")


class EnableCheckTests(unittest.TestCase):
    def setUp(self):
        self.backend = EnableBackend()
        self.stop = FakeStop()

    def check(self, *, execute=True, **kwargs):
        return check_enable(
            self.backend, self.stop, execute=execute, clock=lambda: self.stop.now, **kwargs
        )

    def test_preview_reports_actions_without_any_hardware_write(self):
        for ctrl_mode in (0, 1):
            self.backend.ctrl_mode = ctrl_mode
            result = self.check(execute=False)
            self.assertTrue(result["ready"])
            self.assertFalse(result["executed"])
            self.assertFalse(result["position_target_sent"])
            self.assertEqual(self.backend.calls, [])
            self.assertEqual(
                result["planned_actions"],
                ["enable_six_arm_motors", "select_CAN_MOVE_J", "verify_feedback"],
            )

    def test_nonstandby_and_old_target_arrival_bit_are_not_startup_gates(self):
        self.backend.ctrl_mode = 1
        self.backend.at_rest = False
        result = self.check()
        self.assertTrue(result["executed"])
        self.assertFalse(result["before"]["standby"])
        self.assertFalse(result["before"]["controller_reports_target_reached"])
        self.assertEqual(self.backend.calls, ["enable", "mode"])

    def test_nero_order_preserves_nonzero_and_out_of_command_range_feedback(self):
        result = self.check()
        self.assertTrue(result["executed"])
        self.assertEqual(self.backend.calls, ["enable", "mode"])
        self.assertEqual(result["before"]["positions_rad"], result["after"]["positions_rad"])
        self.assertLess(result["after"]["positions_deg"][1], 0)
        self.assertGreater(result["after"]["positions_deg"][2], 0)
        self.assertEqual(result["max_drift_deg"], 0)
        self.assertGreaterEqual(result["observed_enabled_s"], 1.0)
        self.assertFalse(result["position_target_sent"])
        self.assertEqual(result["after"]["ctrl_mode"], 1)
        self.assertEqual(result["after"]["mode_feed"], 1)

    def test_already_enabled_nonstandby_arm_only_needs_mode_selection(self):
        self.backend.enabled = (True,) * 6
        self.backend.ctrl_mode = 1
        self.backend.mode_feed = 0
        self.check()
        self.assertEqual(self.backend.calls, ["mode"])

    def test_partial_enable_is_completed_in_software(self):
        self.backend.enabled = (True, False, False, False, False, False)
        self.check()
        self.assertEqual(self.backend.calls, ["enable", "mode"])

    def test_optional_enable_permission_checked_before_writes(self):
        with self.assertRaisesRegex(MotionError, "--enable"):
            self.check(allow_enable=False)
        self.assertEqual(self.backend.calls, [])

    def test_enable_timeout_bounds_retries_and_requests_stop(self):
        self.backend.acknowledge = False
        with self.assertRaisesRegex(MotionError, "within 2 seconds.*stop requested"):
            self.check()
        self.assertEqual(self.backend.calls.count("enable"), 10)
        self.assertEqual(self.backend.calls[-1], "stop")
        self.assertNotIn("mode", self.backend.calls)

    def test_mode_selection_requires_real_feedback_acknowledgement(self):
        self.backend.mode_acknowledge = False
        with self.assertRaisesRegex(MotionError, "waiting for CAN MOVE J.*stop requested"):
            self.check()
        self.assertEqual(self.backend.calls, ["enable", "mode", "stop"])

    def test_observed_motion_is_diagnostic_and_does_not_request_stop(self):
        self.stop.on_wait = lambda: setattr(self.backend, "positions", (math.radians(1),) * 6)
        result = self.check()
        self.assertTrue(result["ready"])
        self.assertGreater(result["max_drift_deg"], 0.5)
        self.assertEqual(self.backend.calls, ["enable", "mode"])

    def test_enable_and_mode_drift_do_not_add_gates_missing_from_nero(self):
        initial = self.backend.positions
        for phase in ("after_enable_request", "after_CAN_MOVE_J_request"):
            with self.subTest(phase=phase):
                self.backend = EnableBackend()
                self.stop = FakeStop()

                def move_after_request(request_phase=phase):
                    if request_phase == "after_enable_request" or "mode" in self.backend.calls:
                        changed = list(initial)
                        changed[4] -= math.radians(0.575)
                        self.backend.positions = tuple(changed)

                self.stop.on_wait = move_after_request
                result = self.check()
                self.assertAlmostEqual(result["max_drift_deg"], 0.575)
                self.assertEqual(self.backend.calls, ["enable", "mode"])
                self.assertFalse(result["position_target_sent"])

    def test_drift_before_control_writes_is_not_a_startup_gate(self):
        original_read = self.backend.read
        reads = 0

        def read_with_drift():
            nonlocal reads
            reads += 1
            if reads == 2:
                changed = list(self.backend.positions)
                changed[1] += math.radians(0.575)
                self.backend.positions = tuple(changed)
            return original_read()

        self.backend.read = read_with_drift
        result = self.check()
        self.assertAlmostEqual(result["max_drift_deg"], 0.575)
        self.assertEqual(self.backend.calls, ["enable", "mode"])

    def test_feedback_loss_requests_stop(self):
        self.stop.on_wait = lambda: setattr(self.backend, "error", "stale feedback")
        with self.assertRaisesRegex(MotionError, "stale feedback.*stop requested"):
            self.check()
        self.assertEqual(self.backend.calls, ["enable", "stop"])

    def test_mode_or_enable_loss_after_confirmation_requests_stop(self):
        for attribute, value in [("mode_feed", 0), ("enabled", (False,) * 6)]:
            self.backend = EnableBackend()
            self.stop = FakeStop()

            def lose_feedback(a=attribute, v=value):
                if self.stop.now > 0.1:
                    setattr(self.backend, a, v)

            self.stop.on_wait = lose_feedback
            with self.assertRaisesRegex(MotionError, "stop requested"):
                self.check()
            self.assertEqual(self.backend.calls, ["enable", "mode", "stop"])

    def test_cancellation_requests_stop_after_enable(self):
        self.stop.on_wait = lambda: setattr(self.stop, "stopped", True)
        with self.assertRaisesRegex(MotionError, "cancelled.*stop requested"):
            self.check()
        self.assertEqual(self.backend.calls, ["enable", "stop"])

    def test_cancelled_before_start_has_no_writes(self):
        self.stop.stopped = True
        with self.assertRaisesRegex(MotionError, "cancelled"):
            self.check()
        self.assertEqual(self.backend.calls, [])

    def test_stop_failure_is_reported_without_reset_or_disable(self):
        self.stop.on_wait = lambda: setattr(self.backend, "error", "stale feedback")
        with (
            patch.object(self.backend, "request_stop", side_effect=OSError("CAN unavailable")),
            self.assertRaisesRegex(MotionError, "stop request failed.*CAN unavailable"),
        ):
            self.check()

    def test_backend_stop_is_only_stop_0x01(self):
        piper = Mock(spec=["MotionCtrl_1"])
        JointMotionBackend(piper, None).request_stop()
        piper.MotionCtrl_1.assert_called_once_with(
            emergency_stop=1, track_ctrl=0, grag_teach_ctrl=0
        )

    def test_entry_closes_and_restores_signals_on_error(self):
        previous = signal.getsignal(signal.SIGINT)
        with (
            patch(
                "rollio_device_piper.startup.JointMotionBackend.connect", return_value=self.backend
            ),
            patch("rollio_device_piper.startup.check_enable", side_effect=RuntimeError("failed")),
            self.assertRaisesRegex(RuntimeError, "failed"),
        ):
            run_enable_check("can0", execute=True)
        self.assertEqual(self.backend.calls, ["close"])
        self.assertEqual(signal.getsignal(signal.SIGINT), previous)

    def test_cli_defaults_to_preview(self):
        stdout = io.StringIO()
        with (
            patch(
                "rollio_device_piper.startup.run_enable_check", return_value={"executed": False}
            ) as run,
            contextlib.redirect_stdout(stdout),
        ):
            self.assertEqual(main(["check-enable", "can0"]), 0)
        run.assert_called_once_with("can0", execute=False)
        self.assertFalse(json.loads(stdout.getvalue())["executed"])

    def test_cli_blocked_preview_keeps_structured_diagnostics(self):
        result = self.check(execute=False, allow_enable=False)
        stdout = io.StringIO()
        with (
            patch("rollio_device_piper.startup.run_enable_check", return_value=result),
            contextlib.redirect_stdout(stdout),
        ):
            self.assertEqual(main(["check-enable", "can0"]), 1)
        report = json.loads(stdout.getvalue())
        self.assertFalse(report["ready"])
        self.assertIn("--enable", report["readiness_issues"][0])
        self.assertEqual(self.backend.calls, [])
