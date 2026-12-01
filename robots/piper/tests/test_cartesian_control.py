import contextlib
import copy
import io
import json
import math
import signal
import subprocess
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from rollio_device_piper.cartesian_control import move_pose, offline_ik, plan_pose, solve_pose_goal
from rollio_device_piper.cli import main
from rollio_device_piper.ik import IKResult
from rollio_device_piper.joint_control import execute_trajectory
from rollio_device_piper.kinematics import PiperModel, pose_error
from rollio_device_piper.motion import JointLimits, MotionError
from rollio_device_piper.targets import PoseTarget, TargetCache
from test_ik import HAS_PIN, REFERENCE_Q, piper_report
from test_joint_control import FakeBackend, FakeStop


class ArgumentTests(unittest.TestCase):
    def test_bad_arguments_fail_before_sdk_connection_or_model_loading(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "report.json"
            path.write_text(json.dumps(piper_report()))
            cases = [
                {},
                {"offset_m": [0, 0]},
                {"offset_m": [math.nan, 0, 0]},
                {"target_pose7": [0] * 7},
                {"offset_m": [0, 0, 0], "enable": True},
                {"offset_m": [0, 0, 0], "duration_s": 0},
                {"offset_m": [0, 0, 0], "duration_s": math.inf},
                {"offset_m": [0, 0, 0], "frequency_hz": 0},
                {"offset_m": [0, 0, 0], "frequency_hz": 1000},
                {"offset_m": [0, 0, 0], "trace_path": path},
                {"offset_m": [0, 0, 0], "trace_path": path, "execute": True},
            ]
            with (
                patch("rollio_device_piper.joint_control.JointMotionBackend.connect") as connect,
                patch("rollio_device_piper.cartesian_control.PiperModel") as model,
            ):
                for args in cases:
                    with self.subTest(args=args), self.assertRaises((ValueError, MotionError)):
                        move_pose("can0", path, **args)
                connect.assert_not_called()
                model.assert_not_called()


@unittest.skipUnless(HAS_PIN, "Cartesian IK tests require Pinocchio")
class PlanningTests(unittest.TestCase):
    def setUp(self):
        self.model = PiperModel()
        self.limits = JointLimits.from_report(piper_report(), "can0")

    def test_outside_measured_angles_are_kept_for_fk_and_only_ik_seed_is_bounded(self):
        measured = list(REFERENCE_Q)
        measured[4] = self.limits.minimum[4] - math.radians(0.072)
        target = self.model.end_effector_pose7(REFERENCE_Q)
        solution = IKResult(REFERENCE_Q, True, 1, 0, 0, "converged")
        with patch("rollio_device_piper.cartesian_control.solve", return_value=solution) as solver:
            goal = solve_pose_goal(self.model, self.limits, measured, target_pose7=target)
        self.assertEqual(goal.start_rad, tuple(measured))
        self.limits.check(solver.call_args.kwargs["q0"])
        self.limits.check(goal.target_rad)

    def test_small_offset_rounds_wire_command_and_verifies_fk_endpoint(self):
        plan = plan_pose(self.model, self.limits, REFERENCE_Q, offset_m=[0, 0, 0.001])
        self.assertTrue(plan.ik.converged)
        expected = self.model.end_effector_pose7(REFERENCE_Q)
        expected[2] += 0.001
        position, rotation = pose_error(
            self.model.end_effector_pose7(plan.trajectory.target), expected
        )
        self.assertLessEqual(position, 1e-4)
        self.assertLessEqual(rotation, 1e-4)
        self.assertEqual(plan.trajectory.target, self.limits.quantize(plan.trajectory.target))
        self.assertEqual(plan.describe()["planning"], "joint_space_quintic_MOVE_J")

    def test_orientation_goal_uses_xyzw_and_same_link6_endpoint(self):
        target_q = list(REFERENCE_Q)
        target_q[5] += math.radians(0.5)
        target = self.model.end_effector_pose7(target_q)
        plan = plan_pose(self.model, self.limits, REFERENCE_Q, target_pose7=target)
        self.assertLess(pose_error(plan.command_pose7, target)[1], 1e-4)

    def test_cartesian_goals_above_5_mm_and_2_degrees_are_not_commissioning_rejected(self):
        far_rotation = list(REFERENCE_Q)
        far_rotation[5] += math.radians(8)
        translated = plan_pose(self.model, self.limits, REFERENCE_Q, offset_m=[0, 0, 0.01])
        self.assertTrue(translated.ik.converged)
        rotated = plan_pose(
            self.model,
            self.limits,
            REFERENCE_Q,
            target_pose7=self.model.end_effector_pose7(far_rotation),
        )
        self.assertTrue(rotated.ik.converged)
        self.assertGreater(abs(rotated.trajectory.target[5] - REFERENCE_Q[5]), math.radians(5))

    def test_continuous_pose_goal_does_not_run_finite_trajectory_speed_checks(self):
        slow = replace(self.limits, velocity=(1e-7,) * 6, acceleration=(1e-7,) * 6)
        cache = TargetCache(slow, REFERENCE_Q, model=self.model)
        goal = self.model.end_effector_pose7(REFERENCE_Q)
        goal[2] += 0.01
        cache.offer(PoseTarget(tuple(goal)), REFERENCE_Q)
        self.assertLess(cache.last_ik.position_error_m, 0.01)
        self.assertEqual(cache.accepted_updates, 1)
        with self.assertRaisesRegex(MotionError, "velocity"):
            plan_pose(self.model, slow, REFERENCE_Q, target_pose7=goal)

    def test_partial_is_accepted_but_false_convergence_is_rejected(self):
        wrong = IKResult(REFERENCE_Q, False, 2, 0.001, 0, "joint_limit_or_local_stagnation")
        with patch("rollio_device_piper.cartesian_control.solve", return_value=wrong):
            plan = plan_pose(self.model, self.limits, REFERENCE_Q, offset_m=[0, 0, 0.001])
        self.assertTrue(plan.describe()["partial_solution"])
        self.assertAlmostEqual(plan.command_position_error_m, 0.001)
        self.assertTrue(plan.describe()["planning_warnings"])
        wrong = IKResult(REFERENCE_Q, True, 2, 0, 0, "converged")
        with (
            patch("rollio_device_piper.cartesian_control.solve", return_value=wrong),
            self.assertRaisesRegex(MotionError, "encoded.*FK"),
        ):
            plan_pose(self.model, self.limits, REFERENCE_Q, offset_m=[0, 0, 0.001])

    def test_partial_cache_uses_last_accepted_ik_seed_and_rejects_malformed_update(self):
        goal = self.model.end_effector_pose7(REFERENCE_Q)
        goal[1] += 0.03
        cache = TargetCache(self.limits, REFERENCE_Q, model=self.model)
        cache.offer(PoseTarget(tuple(goal)), REFERENCE_Q)
        self.assertEqual(cache.partial_updates, 1)
        self.assertFalse(cache.last_ik.converged)
        self.assertLess(cache.last_ik.position_error_m, 0.03)
        seed = cache.goal
        for bad in (None, (0.0,) * 4, (math.nan,) * 7):
            with self.assertRaises((ValueError, TypeError, MotionError)):
                cache.offer(PoseTarget(bad), REFERENCE_Q)
            self.assertEqual(cache.goal, seed)
        first_error = cache.last_ik.position_error_m
        cache.offer(PoseTarget(tuple(goal)), REFERENCE_Q)
        self.assertEqual(cache.last_accepted_seed, seed)
        self.assertLess(cache.last_ik.position_error_m, first_error)

    def test_partial_moving_away_and_numerical_failure_are_rejected(self):
        from rollio_device_piper.ik import solve

        reverse = self.model.end_effector_pose7(REFERENCE_Q)
        reverse[2] -= 0.001
        other = solve(self.model, reverse, q0=REFERENCE_Q, limits=self.limits)
        for q, reason, message in (
            (other.positions_rad, "iteration_limit", "moves away"),
            (REFERENCE_Q, "numerical_failure", "numerical failure"),
        ):
            with (
                patch(
                    "rollio_device_piper.cartesian_control.solve",
                    return_value=IKResult(q, False, 1, 0, 0, reason),
                ),
                self.assertRaisesRegex(MotionError, message),
            ):
                plan_pose(self.model, self.limits, REFERENCE_Q, offset_m=[0, 0, 0.001])

    def test_large_ik_output_must_still_pass_encoded_fk_verification(self):
        jumped = list(REFERENCE_Q)
        jumped[5] += math.radians(6)
        wrong = IKResult(tuple(jumped), True, 2, 0, 0, "converged")
        with (
            patch("rollio_device_piper.cartesian_control.solve", return_value=wrong),
            self.assertRaisesRegex(MotionError, "encoded.*FK"),
        ):
            plan_pose(self.model, self.limits, REFERENCE_Q, offset_m=[0, 0, 0.001])


@unittest.skipUnless(HAS_PIN, "Cartesian IK tests require Pinocchio")
class EntryTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "report.json"
        self.report = piper_report()
        self.path.write_text(json.dumps(self.report))
        self.backend = FakeBackend()
        self.backend.positions = REFERENCE_Q
        self.connect = self.enterContext(
            patch(
                "rollio_device_piper.joint_control.JointMotionBackend.connect",
                return_value=self.backend,
            )
        )
        self.inspect = self.enterContext(
            patch("rollio_device_piper.joint_control.collect_device_info", return_value=self.report)
        )

    def test_preview_uses_live_nonzero_feedback_and_never_enables_selects_or_sends(self):
        result = move_pose("can0", self.path, offset_m=[0, 0, 0.001])
        self.assertFalse(result["executed"])
        self.assertTrue(result["ik"]["converged"])
        self.assertEqual(result["target_host_hz"], 200)
        self.assertEqual(result["controller"], "js")
        self.assertEqual(result["start_rad"], self.limits().quantize(REFERENCE_Q))
        self.assertEqual(self.backend.calls, [("close",)])

    def limits(self):
        return JointLimits.from_report(self.report, "can0")

    def test_execution_reuses_same_backend_and_common_move_j_controller(self):
        fake_stop = FakeStop()
        original = signal.getsignal(signal.SIGINT)
        self.backend.enabled = (False,) * 6

        def execute(backend, trajectory, stop, *, allow_enable, **kwargs):
            self.assertIs(backend, self.backend)
            return execute_trajectory(
                backend,
                trajectory,
                fake_stop,
                allow_enable=allow_enable,
                clock=lambda: fake_stop.now,
                **kwargs,
            )

        with patch(
            "rollio_device_piper.joint_control.execute_trajectory", side_effect=execute
        ) as dispatch:
            result = move_pose(
                "can0",
                self.path,
                offset_m=[0, 0, 0.001],
                execute=True,
                enable=True,
                controller_mode="move_j",
            )
        dispatch.assert_called_once()
        self.assertEqual(dispatch.call_args.kwargs["frequency_hz"], 200)
        self.connect.assert_called_once_with("can0")
        self.assertTrue(result["executed"])
        self.assertTrue(result["target_reached"])
        self.assertEqual(self.backend.calls[:2], [("enable",), ("mode",)])
        self.assertEqual(self.backend.calls[-1], ("close",))
        self.assertFalse(any(c == ("send", (0.0,) * 6) for c in self.backend.calls))
        self.assertEqual(signal.getsignal(signal.SIGINT), original)

    def test_js_cartesian_dispatch_uses_same_model_backend_and_common_interface(self):
        from test_js_controller import JSFakeBackend

        fake_stop = FakeStop()
        self.backend = JSFakeBackend(fake_stop)
        self.backend.positions = REFERENCE_Q
        self.connect.return_value = self.backend

        def execute(backend, trajectory, stop, **kwargs):
            self.assertIs(backend, self.backend)
            self.assertEqual(kwargs["controller_mode"], "js")
            return execute_trajectory(
                backend, trajectory, fake_stop, clock=lambda: fake_stop.now, **kwargs
            )

        with patch("rollio_device_piper.joint_control.execute_trajectory", side_effect=execute):
            result = move_pose("can0", self.path, offset_m=[0, 0, 0.001], execute=True)
        self.assertTrue(result["target_reached"])
        self.assertEqual(result["controller"], "js")
        self.assertEqual(result["planning"], "joint_space_quintic_JS")
        self.assertFalse(result["mode_flag_feedback_verified"])
        self.assertEqual(self.backend.calls.count(("js_mode",)), 1)
        self.assertEqual(self.backend.calls[-1], ("close",))

    def test_invalid_ik_prevents_execution_even_with_enable_and_always_closes(self):
        failed = IKResult((math.nan,) * 6, False, 3, 0.001, 0.01, "numerical_failure")
        with (
            patch("rollio_device_piper.cartesian_control.solve", return_value=failed),
            patch("rollio_device_piper.joint_control.execute_trajectory") as execute,
        ):
            with self.assertRaisesRegex(MotionError, "finite"):
                move_pose("can0", self.path, offset_m=[0, 0, 0.001], execute=True, enable=True)
            execute.assert_not_called()
        self.assertEqual(self.backend.calls, [("close",)])

    def test_partial_execution_reports_unreached_original_goal(self):
        partial = IKResult(REFERENCE_Q, False, 1, 0.001, 0, "iteration_limit")
        with (
            patch("rollio_device_piper.cartesian_control.solve", return_value=partial),
            patch("rollio_device_piper.joint_control.execute_trajectory", return_value=REFERENCE_Q),
        ):
            result = move_pose("can0", self.path, offset_m=[0, 0, 0.001], execute=True)
        self.assertTrue(result["executed"])
        self.assertFalse(result["target_reached"])
        self.assertTrue(result["partial_solution"])
        self.assertAlmostEqual(result["final_position_error_m"], 0.001)

    def test_changed_report_and_nonfinite_feedback_are_rejected_without_motion(self):
        changed = copy.deepcopy(self.report)
        changed["joints"][0]["angle_speed"]["max_position_rad"] = 1.0
        self.inspect.return_value = changed
        with self.assertRaisesRegex(MotionError, "differ"):
            move_pose("can0", self.path, offset_m=[0, 0, 0.001], execute=True, enable=True)
        self.assertEqual(self.backend.calls, [("close",)])
        self.inspect.return_value = self.report
        self.backend.calls.clear()
        self.backend.positions = (0, float("nan"), 0, 0, 0, 0)
        with self.assertRaisesRegex(MotionError, "start feedback"):
            move_pose("can0", self.path, offset_m=[0, 0, 0.001], execute=True, enable=True)
        self.assertEqual(self.backend.calls, [("close",)])

    def test_cartesian_actual_arrival_failure_is_not_reported_as_success_by_cli(self):
        output = io.StringIO()
        with (
            patch("rollio_device_piper.joint_control.execute_trajectory", return_value=REFERENCE_Q),
            contextlib.redirect_stdout(output),
        ):
            code = main(
                [
                    "move-pose",
                    "can0",
                    "--limits-report",
                    str(self.path),
                    "--offset-m",
                    "0",
                    "0",
                    "0.001",
                    "--execute",
                ]
            )
        self.assertEqual(code, 1)
        report = json.loads(output.getvalue())
        self.assertTrue(report["executed"])
        self.assertFalse(report["target_reached"])
        self.assertAlmostEqual(report["final_position_error_m"], 0.001)

    def test_cli_preview_json_and_offline_solver_do_not_mix_state(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = main(
                [
                    "move-pose",
                    "can0",
                    "--limits-report",
                    str(self.path),
                    "--offset-m",
                    "0",
                    "0",
                    "0.001",
                ]
            )
        self.assertEqual(code, 0)
        self.assertFalse(json.loads(output.getvalue())["executed"])
        self.assertEqual(json.loads(output.getvalue())["target_host_hz"], 200)
        self.assertEqual(json.loads(output.getvalue())["controller"], "js")
        self.backend.calls.clear()
        self.connect.reset_mock()
        result = offline_ik(self.path, REFERENCE_Q, offset_m=[0, 0, 0.001])
        self.assertTrue(result["converged"])
        self.assertTrue(result["offline"])
        self.connect.assert_not_called()

    def test_offline_cli_without_sdk_returns_json_and_unreached_goal_returns_nonzero(self):
        # A separate process keeps native numpy/Pinocchio modules out of
        # sys.modules patch restoration and makes a CAN SDK import impossible.
        for offset, expected in [(0.001, 0), (2, 1)]:
            args = [
                "ik",
                "--limits-report",
                str(self.path),
                "--seed-rad",
                *map(str, REFERENCE_Q),
                "--offset-m",
                "0",
                "0",
                str(offset),
            ]
            script = (
                "import sys; sys.modules['piper_sdk'] = None; from rollio_device_piper.cli import main; raise SystemExit(main("
                + repr(args)
                + "))"
            )
            result = subprocess.run(
                [sys.executable, "-c", script], capture_output=True, text=True, timeout=10
            )
            self.assertEqual(result.returncode, expected, result.stderr)
            data = json.loads(result.stdout)
            self.assertEqual(data["converged"], expected == 0)
            self.assertTrue(data["offline"])
