import contextlib
import importlib.util
import io
import json
import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from rollio_device_piper.arm import ArmController
from rollio_device_piper.backend import (
    JointMotionBackend,
    select_joint_follow_mode,
    write_joint_positions_rad,
)
from rollio_device_piper.cli import main
from rollio_device_piper.controllers import JSController, MoveJController, create_arm_controller
from rollio_device_piper.joint_control import execute_trajectory, move_joints
from rollio_device_piper.motion import JointLimits, JointTrajectory, MotionError
from rollio_device_piper.targets import JointTarget
from test_joint_control import FakeBackend, FakeStop
from test_motion import device_report


class JSFakeBackend(FakeBackend):
    """Status frames arrive on the injected clock, independent of reads."""

    def __init__(self, stop):
        super().__init__()
        self.stop = stop
        self.sequence = 0
        self.freeze_after_js = False
        self.frozen = False
        self.js_drift = 0.0
        self.status_bump_on_js = 0

    def read(self):
        state = super().read()
        if not self.frozen:
            self.sequence = round(self.stop.now * 200)
        return replace(
            state, status_frame_sequence=self.sequence, motion_status=int(not state.at_rest)
        )

    def select_js_mode(self):
        self.calls.append(("js_mode",))
        self.frozen = self.freeze_after_js
        self.sequence += self.status_bump_on_js
        if self.js_drift:
            self.positions = tuple(q + self.js_drift for q in self.positions)


class JSControllerTests(unittest.TestCase):
    def setUp(self):
        self.stop = FakeStop()
        self.backend = JSFakeBackend(self.stop)
        self.backend.positions = (0.1, -0.2, 0.3, -0.4, 0.5, -0.6)
        self.limits = JointLimits.from_report(device_report(), "can0")
        goal = list(self.backend.positions)
        goal[5] += math.radians(1)
        self.plan = JointTrajectory.plan(self.limits, self.backend.positions, goal)
        self.controller = create_arm_controller(
            self.backend, mode="js", clock=lambda: self.stop.now
        )

    def test_peer_controller_selection_is_inert_and_has_no_limit_entry(self):
        self.assertIsInstance(self.controller, ArmController)
        self.assertIsInstance(self.controller, JSController)
        self.assertNotIsInstance(self.controller, MoveJController)
        self.assertFalse(hasattr(self.controller, "enter_limits"))
        self.assertEqual(self.backend.calls, [])
        self.assertEqual(self.controller.frequency_hz, 200)

    def test_ordinary_j_then_measured_hold_then_one_js_request_without_zero(self):
        self.backend.enabled = (False,) * 6
        final = self.controller.run(self.plan, self.stop, allow_enable=True)
        self.assertEqual(final, self.plan.target)
        self.assertEqual(
            self.backend.calls[:4],
            [
                ("enable",),
                ("mode",),
                ("send", self.plan.start),
                ("js_mode",),
            ],
        )
        self.assertEqual(self.backend.calls.count(("js_mode",)), 1)
        self.assertEqual(self.backend.calls.count(("mode",)), 1)
        self.assertNotIn(("send", (0.0,) * 6), self.backend.calls)
        self.assertNotIn(("stop",), self.backend.calls)
        self.assertAlmostEqual(self.controller.diagnostics.describe()["achieved_host_hz"], 200)

    def test_js_and_j_share_the_same_time_parameterized_reference(self):
        references = []
        for cls in (MoveJController, JSController):
            backend, stop = JSFakeBackend(FakeStop()), FakeStop()
            backend.stop = stop
            backend.positions = self.plan.start
            controller = cls(backend, clock=lambda stop=stop: stop.now)
            controller.run(self.plan, stop)
            references.append(list(controller.diagnostics.samples))
        self.assertEqual(len(references[0]), len(references[1]))
        for j, js in zip(*references, strict=True):
            self.assertAlmostEqual(j["elapsed_s"], js["elapsed_s"])
            self.assertEqual(j["sent_command_rad"], js["sent_command_rad"])

    def test_changed_start_does_not_add_a_005_degree_gate(self):
        self.backend.positions = tuple(q + math.radians(0.6) for q in self.plan.start)
        self.assertEqual(self.controller.run(self.plan, self.stop), self.plan.target)
        self.assertNotIn(("stop",), self.backend.calls)

    def test_home_completes_from_settled_feedback_with_unreached_point_bit(self):
        self.backend.at_rest = False
        home = (0.0,) * 6
        result = self.controller.return_home(self.limits, home, self.stop, takeover=True)
        self.assertEqual(result["final_feedback_rad"], home)
        self.assertNotIn(("stop",), self.backend.calls)
        # The special arrival policy must not leak into finite commissioning moves.
        with self.assertRaisesRegex(MotionError, "settling timeout.*JS stop requested"):
            self.controller.run(self.plan, self.stop)

    def test_home_residual_062_degree_is_reported_without_arrival_timeout_or_stop(self):
        self.backend.positions = (0, 0, 0, 0, math.radians(-0.620), 0)
        self.backend.follows = False
        self.backend.at_rest = False
        result = self.controller.return_home(self.limits, (0,) * 6, self.stop, takeover=True)
        self.assertAlmostEqual(result["feedback_minus_target_deg"][4], -0.620)
        self.assertEqual(result["completion_policy"], "timed_reference_and_hold")
        self.assertFalse(result["arrival_verified"])
        self.assertEqual(result["fixed_hold_s"], 1.0)
        self.assertGreaterEqual(self.stop.now, 4.0)
        self.assertLess(self.stop.now, 4.5)
        self.assertEqual(self.backend.calls[-1], ("send", (0.0,) * 6))
        self.assertNotIn(("stop",), self.backend.calls)

    def test_home_completes_timed_hold_without_a_stability_gate(self):
        self.backend.positions = (0.0,) * 6

        def oscillate():
            sign = 1 if round(self.stop.now * 20) % 2 else -1
            self.backend.positions = (math.radians(sign * 0.2), 0, 0, 0, 0, 0)

        self.stop.on_wait = oscillate
        result = self.controller.return_home(self.limits, (0,) * 6, self.stop, takeover=True)
        self.assertFalse(result["arrival_verified"])
        self.assertNotIn(("stop",), self.backend.calls)

    def test_home_records_each_actual_sent_target_once(self):
        recorded = []
        self.controller.on_position_command_sent = recorded.append
        self.controller.return_home(self.limits, (0,) * 6, self.stop, takeover=True)
        sent = [call[1] for call in self.backend.calls if call[0] == "send"]
        self.assertGreater(len(sent), 200)
        self.assertEqual(recorded, sent)
        self.assertEqual(recorded[-1], (0,) * 6)
        self.assertTrue(any(q != recorded[0] for q in recorded))

    def test_home_still_stops_on_feedback_mode_and_cancel_faults(self):
        for fault in ("feedback", "mode", "enabled", "cancel"):
            stop = FakeStop()
            backend = JSFakeBackend(stop)
            controller = JSController(backend, clock=lambda stop=stop: stop.now)

            def inject(stop=stop, backend=backend, fault=fault):
                if stop.now < 1.0:
                    return
                if fault == "feedback":
                    backend.error = "stale feedback"
                elif fault == "mode":
                    backend.can_mode = False
                elif fault == "enabled":
                    backend.enabled = (False,) * 6
                else:
                    stop.stopped = True

            stop.on_wait = inject
            with (
                self.subTest(fault=fault),
                self.assertRaisesRegex((MotionError, RuntimeError), "JS stop requested"),
            ):
                controller.return_home(self.limits, (0,) * 6, stop, takeover=True)
            self.assertEqual(backend.calls[-1], ("stop",))

    def test_public_malformed_trajectory_and_old_firmware_reject_before_io(self):
        for bad in (
            replace(self.plan, target=(math.nan,) * 6),
            replace(self.plan, target=(1.5,) * 6),
            replace(self.plan, limits=replace(self.limits, firmware="S-V1.8-3")),
        ):
            with self.assertRaises(MotionError):
                self.controller.run(bad, self.stop)
            self.assertEqual(self.backend.calls, [])

    def test_disabled_without_enable_and_missing_frame_tracking_cannot_enter_js(self):
        self.backend.enabled = (False,) * 6
        with self.assertRaisesRegex(MotionError, "--enable"):
            self.controller.run(self.plan, self.stop)
        self.assertEqual(self.backend.calls, [])
        old_backend = FakeBackend()
        old_backend.positions = self.plan.start
        controller = JSController(old_backend, clock=lambda: self.stop.now)
        with self.assertRaisesRegex(MotionError, "status frames"):
            controller.run(self.plan, self.stop)
        self.assertEqual(old_backend.calls, [])

    def test_drift_during_js_entry_is_not_an_extra_stop_threshold(self):
        self.backend.js_drift = math.radians(0.6)
        self.assertEqual(self.controller.run(self.plan, self.stop), self.plan.target)
        self.assertNotIn(("stop",), self.backend.calls)
        self.assertEqual(self.backend.calls.count(("mode",)), 1)

    def test_new_general_status_is_required_even_when_old_status_reports_can_j(self):
        self.backend.freeze_after_js = True
        # A frame racing with the request itself must not satisfy the later
        # receive fence. No status arrives after the post-send snapshot.
        self.backend.status_bump_on_js = 1
        with self.assertRaisesRegex(MotionError, "no new general status.*JS stop requested"):
            self.controller.run(self.plan, self.stop)
        self.assertEqual(self.backend.calls[-1], ("stop",))

    def test_runtime_faults_request_stop_without_measured_jump_or_mode_fallback(self):
        for fault in ("feedback", "mode", "enabled", "cancel", "stall"):
            stop = FakeStop()
            backend = JSFakeBackend(stop)
            backend.positions = self.plan.start
            controller = JSController(backend, clock=lambda stop=stop: stop.now)

            def inject(fault=fault, stop=stop, backend=backend, controller=controller):
                if controller.diagnostics.count < 5:
                    return
                if fault == "feedback":
                    backend.error = "stale feedback"
                elif fault == "mode":
                    backend.can_mode = False
                elif fault == "enabled":
                    backend.enabled = (False,) * 6
                elif fault == "cancel":
                    stop.stopped = True
                else:
                    stop.now += 0.2

            stop.on_wait = inject
            with (
                self.subTest(fault=fault),
                self.assertRaisesRegex(MotionError, "JS stop requested"),
            ):
                controller.run(self.plan, stop)
            self.assertEqual(backend.calls[-1], ("stop",))
            self.assertEqual(backend.calls.count(("mode",)), 1)
            self.assertEqual(controller.diagnostics.count, 5)

    def test_stop_failure_is_explicit_and_never_resets_or_disables(self):
        self.backend.freeze_after_js = True
        with (
            patch.object(self.backend, "request_stop", side_effect=RuntimeError("send failed")),
            self.assertRaisesRegex(MotionError, "stop request failed.*physical emergency stop"),
        ):
            self.controller.run(self.plan, self.stop)
        self.assertEqual(self.backend.calls.count(("mode",)), 1)

    def test_continuous_api_reuses_unfiltered_cache_and_200_hz(self):
        initial = self.backend.positions
        supplied = False

        def source(state):
            nonlocal supplied
            if self.stop.now >= 3.7:
                self.stop.stopped = True
            if not supplied:
                supplied = True
                return JointTarget(tuple(q + 0.01 for q in initial))
            return None

        final = self.controller.follow_targets(self.limits, source, self.stop)
        self.assertLess(max(abs(a - b - 0.01) for a, b in zip(final, initial, strict=True)), 1e-4)
        self.assertAlmostEqual(self.controller.diagnostics.describe()["achieved_host_hz"], 200)
        self.assertNotIn(("stop",), self.backend.calls)

    def test_trace_identifies_js_and_does_not_claim_mode_flag_acknowledgement(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "js.json"
            execute_trajectory(
                self.backend,
                self.plan,
                self.stop,
                controller_mode="js",
                clock=lambda: self.stop.now,
                trace_path=path,
            )
            result = json.loads(path.read_text())
        self.assertEqual(result["controller"], "js")
        self.assertEqual(result["requested_mode_parameters"]["is_mit_mode"], 0xAD)
        self.assertFalse(result["mode_flag_feedback_verified"])
        self.assertEqual(result["target_host_hz"], 200)


class JSCommandTests(unittest.TestCase):
    def test_backend_js_selection_does_not_send_joint_mit_commands(self):
        piper = Mock(spec=["MotionCtrl_2"])
        select_joint_follow_mode(piper)
        piper.MotionCtrl_2.assert_called_once_with(
            ctrl_mode=1,
            move_mode=1,
            move_spd_rate_ctrl=10,
            is_mit_mode=0xAD,
        )

    def test_cli_js_preview_uses_live_angles_without_motion_writes(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "report.json"
            path.write_text(json.dumps(device_report()))
            backend = FakeBackend()
            with (
                patch(
                    "rollio_device_piper.joint_control.JointMotionBackend.connect",
                    return_value=backend,
                ),
                patch(
                    "rollio_device_piper.joint_control.collect_device_info",
                    return_value=device_report(),
                ),
                contextlib.redirect_stdout(io.StringIO()) as output,
            ):
                code = main(
                    [
                        "move-joints",
                        "can0",
                        "--limits-report",
                        str(path),
                        "--offset-deg",
                        "0",
                        "0",
                        "0",
                        "0",
                        "0",
                        "1",
                        "--controller",
                        "js",
                    ]
                )
            result = json.loads(output.getvalue())
        self.assertEqual(code, 0)
        self.assertFalse(result["executed"])
        self.assertEqual(result["controller"], "js")
        self.assertEqual(backend.calls, [("close",)])

    def test_unknown_and_reserved_controller_reject_before_connection(self):
        with patch("rollio_device_piper.joint_control.JointMotionBackend.connect") as connect:
            for mode in ("invalid", "mit"):
                with self.assertRaises(MotionError):
                    move_joints(
                        "can0", Path("missing.json"), target_rad=[0] * 6, controller_mode=mode
                    )
            connect.assert_not_called()

    @unittest.skipUnless(importlib.util.find_spec("piper_sdk"), "installed SDK required")
    def test_real_sdk_js_wire_frames_without_opening_can(self):
        from piper_sdk import C_PiperInterface_V3

        class OfflineWirePiper(C_PiperInterface_V3):
            pass

        with (
            patch("can.interface.Bus", side_effect=AssertionError("CAN must not open")),
            patch("can.Bus", side_effect=AssertionError("CAN must not open")),
        ):
            piper = OfflineWirePiper("offline-js-wire", judge_flag=False, can_auto_init=False)
            success = object()
            send = Mock(return_value=success)
            # With can_auto_init=False the SDK has no transport. Replace only
            # that boundary; real MotionCtrl_2 / JointCtrl and parser run.
            piper._arm_can = SimpleNamespace(
                CAN_STATUS=SimpleNamespace(SEND_MESSAGE_SUCCESS=success), SendCanMessage=send
            )
            backend = JointMotionBackend(piper, None)
            backend.select_js_mode()
            write_joint_positions_rad(piper, (0, 0.1, -0.1, 0, 0, 0.01))
        frames = [(call.args[0], bytes(call.args[1])) for call in send.call_args_list]
        self.assertEqual([i for i, _ in frames], [0x151, 0x155, 0x156, 0x157])
        self.assertEqual(frames[0][1], bytes([1, 1, 10, 0xAD, 0, 0, 0, 0]))
        self.assertEqual(frames[-1][1][-4:], (573).to_bytes(4, "big", signed=True))

    def test_sdk_send_status_failure_is_raised_and_close_still_delegates(self):
        success = object()
        transport = SimpleNamespace(
            CAN_STATUS=SimpleNamespace(SEND_MESSAGE_SUCCESS=success),
            SendCanMessage=Mock(return_value="SEND_FAILED"),
            Close=Mock(),
        )
        piper = SimpleNamespace(_arm_can=transport)
        JointMotionBackend(piper, None)
        with self.assertRaisesRegex(RuntimeError, "CAN send failed for 0x151"):
            piper._arm_can.SendCanMessage(0x151, bytes(8))
        transport.SendCanMessage.return_value = success
        self.assertIs(piper._arm_can.SendCanMessage(0x155, bytes(8)), success)
        piper._arm_can.Close()
        transport.Close.assert_called_once()
