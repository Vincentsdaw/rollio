import ast
import contextlib
import importlib.util
import io
import json
import math
import tempfile
import unittest
from pathlib import Path

from rollio_device_piper.controllers import create_arm_controller
from rollio_device_piper.controllers.move_j import MoveJController
from rollio_device_piper.joint_control import execute_trajectory
from rollio_device_piper.motion import (
    MAX_COMMAND_JOINT_DELTA_RAD,
    JointLimits,
    JointTrajectory,
    MotionError,
    clamp_joint_step,
)
from rollio_device_piper.targets import JointTarget, TargetCache
from rollio_device_piper.timing import Deadline, LoopDiagnostics
from test_joint_control import FakeBackend, FakeStop
from test_motion import device_report


class FollowingTests(unittest.TestCase):
    def setUp(self):
        self.backend = FakeBackend()
        self.stop = FakeStop()
        self.limits = JointLimits.from_report(device_report(), "can0")

    def test_nero_command_increment_clamp_preserves_goal_and_walks_from_prior_send(self):
        goal = (math.radians(12), math.radians(-12), 0.0, 0.01, -0.01, 0.0)
        first = clamp_joint_step(goal, (0.0,) * 6)
        second = clamp_joint_step(goal, first)
        third = clamp_joint_step(goal, second)
        self.assertAlmostEqual(MAX_COMMAND_JOINT_DELTA_RAD, math.radians(7))
        self.assertAlmostEqual(math.degrees(first[0]), 7)
        self.assertAlmostEqual(math.degrees(first[1]), -7)
        self.assertAlmostEqual(math.degrees(second[0]), 12)
        self.assertEqual(third, goal)
        self.assertEqual(goal[0], math.radians(12))
        for bad in ([0.0] * 5, [math.nan] * 6):
            with self.assertRaises(MotionError):
                clamp_joint_step(bad, first)

    def test_controller_first_send_uses_measured_q_then_prior_sent_q_not_lagged_feedback(self):
        self.backend.positions = self.limits.quantize((math.radians(12),) * 6)
        self.backend.follows = False
        controller = MoveJController(self.backend, clock=lambda: self.stop.now)
        sent = []
        for _ in range(3):
            sent.append(controller._send_position(self.backend.positions, (0.0,) * 6, self.limits))
        self.assertAlmostEqual(math.degrees(sent[0][0]), 5)
        self.assertAlmostEqual(math.degrees(sent[1][0]), 0)
        self.assertEqual(sent[2], (0.0,) * 6)
        self.assertAlmostEqual(math.degrees(self.backend.positions[0]), 12)

    @unittest.skipUnless(importlib.util.find_spec("numpy"), "Nero clamp uses NumPy")
    def test_step_clamp_matches_nero_algorithm_with_user_selected_7_degree_parameter(self):
        import numpy as np

        source = Path(__file__).resolve().parents[2] / "nero/src/rollio_device_nero/runtime/arm.py"
        tree = ast.parse(source.read_text())
        # Execute only Nero's pure constant/function, never its driver imports.
        nodes = [
            node
            for node in tree.body
            if (
                isinstance(node, ast.AnnAssign)
                and isinstance(node.target, ast.Name)
                and node.target.id == "MAX_COMMAND_JOINT_DELTA_RAD"
            )
            or (
                isinstance(node, ast.FunctionDef) and node.name == "_clamp_p_des_to_max_joint_delta"
            )
        ]
        self.assertEqual(len(nodes), 2)
        namespace = {"math": math, "np": np}
        exec(compile(ast.Module(body=nodes, type_ignores=[]), str(source), "exec"), namespace)
        self.assertAlmostEqual(namespace["MAX_COMMAND_JOINT_DELTA_RAD"], math.radians(5))
        # Nero's original source stays at 5 degrees; compare its algorithm
        # with the explicit PiPER user setting, not an alleged Nero default.
        namespace["MAX_COMMAND_JOINT_DELTA_RAD"] = MAX_COMMAND_JOINT_DELTA_RAD
        nero_clamp = namespace["_clamp_p_des_to_max_joint_delta"]
        reference = np.zeros(6)
        goal = np.array([0.5, -0.5, 0.01, -0.01, 0.0, 0.2])
        for _ in range(10):
            expected = nero_clamp(goal, reference)
            actual = clamp_joint_step(goal.tolist(), reference.tolist())
            np.testing.assert_allclose(actual, expected, atol=1e-15, rtol=0)
            reference = expected

    def test_deadlines_remove_work_time_drift_and_skip_overrun_without_burst(self):
        deadline = Deadline(50, lambda: self.stop.now)
        starts = []
        for _ in range(5):
            starts.append(self.stop.now)
            self.stop.now += 0.003
            deadline.wait(self.stop)
        self.assertEqual([round(t, 6) for t in starts], [0, 0.02, 0.04, 0.06, 0.08])
        self.stop.now += 0.057
        deadline.wait(self.stop)
        self.assertAlmostEqual(self.stop.now, 0.16)
        self.assertEqual(deadline.missed_slots, 2)

    def test_250_hz_is_opt_in_and_trace_preserves_commands_and_prior_feedback(self):
        plan = JointTrajectory.plan(self.limits, [0] * 6, [0, 0, 0, 0, 0, 0.005], 0.5)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trace.json"
            diagnostics = {}
            final = execute_trajectory(
                self.backend,
                plan,
                self.stop,
                frequency_hz=250,
                diagnostics=diagnostics,
                trace_path=path,
                controller_mode="move_j",
                clock=lambda: self.stop.now,
            )
            trace = json.loads(path.read_text())
            before = list(self.backend.calls)
            with self.assertRaises(FileExistsError):
                execute_trajectory(self.backend, plan, self.stop, trace_path=path)
            self.assertEqual(before, self.backend.calls)
        self.assertEqual(final, plan.target)
        self.assertAlmostEqual(diagnostics["achieved_host_hz"], 250)
        self.assertEqual(trace["outcome"], "completed")
        self.assertIn("measured_before_send_rad", trace["samples"][0])
        self.assertEqual(MoveJController(self.backend).frequency_hz, 200)

    def test_cache_accepts_large_in_limit_goal_and_preserves_it_on_invalid_update(self):
        cache = TargetCache(self.limits, [0] * 6)
        cache.offer(JointTarget((0.5,) * 6), (0.0,) * 6)
        goal = cache.goal
        cache.offer(None, (0.0,) * 6)
        self.assertEqual(cache.goal, goal)
        self.assertFalse(hasattr(cache, "velocity"))
        for bad in ((math.nan,) * 6, (0.0,) * 5):
            with self.assertRaises(MotionError):
                cache.offer(JointTarget(bad), (0.0,) * 6)
            self.assertEqual(cache.goal, goal)
        cache.offer(JointTarget((10.0,) * 6), (0.0,) * 6)
        self.limits.check(cache.goal)
        self.assertEqual(cache.goal, self.limits.clip((10.0,) * 6))

    def test_continuous_goal_uses_7_degree_steps_without_filter_at_all_rates_and_controllers(self):
        from test_js_controller import JSFakeBackend

        for hz in (50, 200, 250):
            for mode in ("move_j", "js"):
                with self.subTest(hz=hz, mode=mode):
                    stop = FakeStop()
                    backend = JSFakeBackend(stop)
                    backend.follows = False  # Feedback stays at zero, not the clamp reference.
                    controller = create_arm_controller(
                        backend, mode=mode, clock=lambda stop=stop: stop.now, frequency_hz=hz
                    )
                    supplied = False

                    def source(state, controller=controller, stop=stop):
                        nonlocal supplied
                        if controller.diagnostics.count >= 3:
                            stop.stopped = True
                        if not supplied:
                            supplied = True
                            return JointTarget((math.radians(20),) * 6)
                        return None

                    controller.follow_targets(self.limits, source, stop)
                    sent = [s["sent_command_rad"][0] for s in controller.diagnostics.samples]
                    self.assertEqual([round(math.degrees(q), 3) for q in sent], [7, 14, 20])
                    self.assertEqual(controller.target_cache.accepted_updates, 1)
                    self.assertAlmostEqual(
                        controller.diagnostics.describe()["achieved_host_hz"], hz
                    )

    def test_continuous_source_once_then_none_keeps_moving_toward_cached_goal(self):
        calls = 0
        controller = create_arm_controller(self.backend, mode="move_j", clock=lambda: self.stop.now)

        def source(state):
            nonlocal calls
            calls += 1
            if calls == 1:
                return JointTarget((0.01,) * 6)
            if calls == 10:
                return JointTarget((math.nan,) * 6)
            if self.stop.now >= 3.5:
                self.stop.stopped = True
            return None

        warnings = io.StringIO()
        with contextlib.redirect_stderr(warnings):
            final = controller.follow_targets(self.limits, source, self.stop)
        self.assertEqual(warnings.getvalue().count("rollio-device-piper:"), 1)
        self.assertLess(abs(final[0] - 0.01), 1e-4)
        self.assertEqual(controller.target_cache.rejected_updates, 1)
        self.assertEqual(controller.target_cache.goal, self.limits.quantize((0.01,) * 6))
        self.assertNotIn(("stop",), self.backend.calls)
        self.assertAlmostEqual(controller.diagnostics.describe()["achieved_host_hz"], 200)

    def test_default_finite_execution_is_200_hz_and_explicit_50_hz_still_works(self):
        from test_js_controller import JSFakeBackend

        plan = JointTrajectory.plan(self.limits, [0] * 6, [0, 0, 0, 0, 0, 0.005], 0.5)
        for options, expected_hz in (({}, 200), ({"frequency_hz": 50}, 50)):
            stop = FakeStop()
            backend = JSFakeBackend(stop)
            diagnostics = {}
            final = execute_trajectory(
                backend,
                plan,
                stop,
                clock=lambda stop=stop: stop.now,
                diagnostics=diagnostics,
                **options,
            )
            self.assertEqual(final, plan.target)
            self.assertEqual(backend.calls.count(("js_mode",)), 1)
            self.assertEqual(diagnostics["target_host_hz"], expected_hz)
            self.assertAlmostEqual(diagnostics["achieved_host_hz"], expected_hz)
            self.assertLessEqual(diagnostics["max_send_interval_s"], 1 / expected_hz + 1e-10)

    def test_source_stall_does_not_send_a_jump(self):
        controller = MoveJController(self.backend, clock=lambda: self.stop.now)

        def source(state):
            self.stop.now += 0.2
            return JointTarget((0.01,) * 6)

        with self.assertRaisesRegex(MotionError, "stalled"):
            controller.follow_targets(self.limits, source, self.stop)
        self.assertTrue(
            all(call[1] == (0.0,) * 6 for call in self.backend.calls if call[0] == "send")
        )

    def test_feedback_loss_during_source_work_prevents_any_new_target(self):
        controller = MoveJController(self.backend, clock=lambda: self.stop.now)

        def source(state):
            self.backend.error = "stale feedback after IK"
            return JointTarget((0.01,) * 6)

        with self.assertRaisesRegex(RuntimeError, "stale feedback"):
            controller.follow_targets(self.limits, source, self.stop)
        self.assertEqual([c for c in self.backend.calls if c[0] == "send"], [("send", (0.0,) * 6)])

    def test_feedback_mode_change_and_cancellation_during_source_work(self):
        for fault in ("mode", "cancel"):
            backend, stop = FakeBackend(), FakeStop()
            controller = MoveJController(backend, clock=lambda stop=stop: stop.now)

            def source(state, backend=backend, stop=stop, fault=fault):
                if fault == "mode":
                    backend.can_mode = False
                else:
                    stop.stopped = True
                return JointTarget((0.01,) * 6)

            if fault == "mode":
                with self.assertRaisesRegex(MotionError, "mode changed"):
                    controller.follow_targets(self.limits, source, stop)
            else:
                controller.follow_targets(self.limits, source, stop)
            self.assertEqual([c for c in backend.calls if c[0] == "send"], [("send", (0.0,) * 6)])

    def test_trace_is_written_on_execution_fault(self):
        plan = JointTrajectory.plan(self.limits, [0] * 6, [0.01] * 6)

        def fail_after_start():
            if self.backend.in_motion:
                self.backend.error = "stale feedback"

        self.stop.on_wait = fail_after_start
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "failed.json"
            with self.assertRaisesRegex(RuntimeError, "stale feedback"):
                execute_trajectory(
                    self.backend,
                    plan,
                    self.stop,
                    clock=lambda: self.stop.now,
                    trace_path=path,
                    controller_mode="move_j",
                )
            trace = json.loads(path.read_text())
        self.assertEqual(trace["outcome"], "failed")
        self.assertGreater(trace["send_calls"], 0)
        self.assertEqual(trace["trajectory"]["target_rad"], list(plan.target))

    def test_slow_loop_warning_uses_achieved_rate(self):
        trace = LoopDiagnostics(50)
        for i in range(51):
            trace.record(i * 0.1, [0] * 6, [0] * 6, [0] * 6, [0] * 6)
        self.assertIn("10.0 Hz below target 50", trace.rate_warning)

    def test_bounded_trace_has_whole_run_counters(self):
        trace = LoopDiagnostics(capacity=2)
        for i in range(10):
            trace.record(i * 0.02, [0] * 6, [0] * 6, [0] * 6, [0] * 6)
        result = trace.describe(include_samples=True)
        self.assertEqual(result["send_calls"], 10)
        self.assertEqual(result["dropped_samples"], 8)
        self.assertEqual(len(result["samples"]), 2)
        self.assertAlmostEqual(result["achieved_host_hz"], 50)
