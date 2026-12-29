import contextlib
import importlib.util
import io
import itertools
import json
import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock, patch

from rollio_device_piper.command_runtime import ArmCommandRuntime, run_motion_device
from rollio_device_piper.config import ChannelConfig, parse_runtime_config
from rollio_device_piper.ipc.types import JointVector15, ParallelVector2, Pose7
from rollio_device_piper.motion import JointLimits, MotionError
from rollio_device_piper.targets import JointTarget, PoseTarget
from test_joint_control import FakeStop
from test_js_controller import JSFakeBackend
from test_motion import device_report


def command_config(*, mode="command-following", controller="js", report="/tmp/report.json"):
    return parse_runtime_config(
        {
            "driver": "piper",
            "id": "can0",
            "interface": "can0",
            "bus_root": "piper-test",
            "motion": {"enabled": True, "limits_report": report, "controller": controller},
            "channels": [
                {"channel_type": "arm", "mode": mode, "publish_states": ["joint_position"]}
            ],
        }
    )


class RuntimeStop(FakeStop):
    def set(self):
        self.stopped = True

    def clear(self):
        self.stopped = False


class FakeMotionIpc:
    def __init__(self):
        self.arm_mode = 0
        self.modes = []
        self.reported = []
        self.targets = (None, None)
        self.shutdown = False
        self.on_publish = lambda mode: None

    def poll_mode_change(self, channel="arm"):
        if channel == "gripper":
            return None
        latest = self.modes[-1] if self.modes else None
        self.modes.clear()
        return latest

    def publish_mode(self):
        self.reported.append(self.arm_mode)
        self.on_publish(self.arm_mode)

    def shutdown_requested(self):
        return self.shutdown

    def poll_targets(self):
        value = self.targets
        self.targets = (None, None)
        return value


class CommandRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.stop = RuntimeStop()
        self.backend = JSFakeBackend(self.stop)
        self.backend.positions = (0.1, -0.2, 0.3, -0.4, 0.5, -0.6)
        self.initial = self.backend.positions
        self.ipc = FakeMotionIpc()
        self.pump = Mock()
        self.pump.step.return_value = True
        self.pump.wait_s.return_value = 0.005
        self.limits = JointLimits.from_report(device_report(), "can0")
        self.runtime = ArmCommandRuntime(
            command_config(),
            self.backend,
            self.ipc,
            self.limits,
            self.stop,
            self.pump,
            model=None,
            clock=lambda: self.stop.now,
            wall_clock=lambda: 1000 + self.stop.now,
        )

    def stamp(self):
        return round((1000 + self.stop.now) * 1e6)

    def joint(self, delta, *, stamp=None):
        return JointVector15.from_values(
            self.stamp() if stamp is None else stamp, [q + delta for q in self.initial]
        )

    def test_disabled_discards_commands_without_any_hardware_writes(self):
        self.runtime.requested_mode = 0
        self.ipc.targets = (self.joint(0.05), None)
        self.stop.on_wait = lambda: self.stop.set() if self.stop.now > 0.03 else None
        self.runtime.run()
        self.assertEqual(self.backend.calls, [])
        self.assertEqual(self.ipc.targets, (None, None))
        self.assertNotIn(3, self.ipc.reported)

    def test_js_200_hz_latest_goal_no_update_and_shutdown_to_measured_hold(self):
        self.ipc.targets = (self.joint(0.05), None)  # history must not be executed
        sent = False

        def tick():
            nonlocal sent
            if self.ipc.arm_mode == 3 and not sent:
                self.ipc.targets = (self.joint(0.01), None)
                sent = True
            if self.stop.now > 3.8:
                self.ipc.shutdown = True

        self.stop.on_wait = tick
        self.runtime.run()
        self.assertTrue(sent)
        self.assertLess(
            max(
                abs(q - old - 0.01)
                for q, old in zip(self.backend.positions, self.initial, strict=True)
            ),
            1e-4,
        )
        self.assertEqual(self.backend.calls.count(("js_mode",)), 1)
        self.assertNotIn(("stop",), self.backend.calls)
        self.assertEqual(self.ipc.reported[-1], 0)
        self.assertAlmostEqual(
            self.runtime.controller.diagnostics.describe()["achieved_host_hz"], 200
        )
        self.assertEqual(
            self.runtime.controller.target_cache.goal,
            self.limits.quantize(tuple(q + 0.01 for q in self.initial)),
        )

    def test_operator_park_moves_six_joints_to_zero_then_acknowledges_disabled(self):
        sent = False

        def tick():
            nonlocal sent
            if self.ipc.arm_mode == 3 and not sent:
                self.ipc.modes = [5]
                sent = True
            elif self.ipc.arm_mode == 5:
                # A duplicate Park request must not be converted to Disabled
                # after the device has acknowledged the parking phase.
                self.ipc.modes = [5]
            elif sent and self.ipc.arm_mode == 0:
                self.stop.set()

        self.stop.on_wait = tick
        self.runtime.run()
        self.assertEqual(self.backend.positions, (0.0,) * 6)
        self.assertGreaterEqual(self.runtime.last_summary["parking"]["duration_s"], 3.0)
        self.assertEqual(self.backend.calls.count(("js_mode",)), 1)
        self.assertNotIn(("stop",), self.backend.calls)
        self.assertIn(5, self.ipc.reported)

    def test_opt_in_gripper_command_applies_both_width_and_enable(self):
        self.runtime.config = replace(
            self.runtime.config,
            motion=replace(
                self.runtime.config.motion, gripper_effort_nm=1.0, gripper_width_and_enable=True
            ),
        )
        self.runtime.gripper_stroke = 0.10
        self.runtime.gripper_requested = True
        self.runtime.gripper_entry_us = self.stamp()
        self.backend.send_gripper_width = Mock()
        self.backend.disable_gripper = Mock()
        self.ipc.poll_gripper_target = Mock(
            side_effect=[
                ParallelVector2.from_values(self.stamp(), [0.04, 1.0]),
                ParallelVector2.from_values(self.stamp() + 1, [0.06, 0.5]),
                ParallelVector2.from_values(self.stamp() + 2, [0.03, 0.0]),
                ParallelVector2.from_values(self.stamp() + 3, [0.02, 1.0]),
            ]
        )
        self.runtime._step_gripper()
        self.runtime._step_gripper()
        self.backend.send_gripper_width.assert_called_once_with(0.04, 1.0)
        self.assertTrue(self.runtime.gripper_active)
        self.runtime._step_gripper()
        self.backend.disable_gripper.assert_called_once_with()
        self.assertFalse(self.runtime.gripper_active)
        self.runtime._step_gripper()
        self.backend.send_gripper_width.assert_called_with(0.02, 1.0)
        self.assertTrue(self.runtime.gripper_active)

    def test_training_samples_cover_operator_park_and_retained_home(self):
        self.runtime.config = replace(
            self.runtime.config,
            motion=replace(
                self.runtime.config.motion,
                record_sent_actions=True,
                record_home_training_actions=True,
                gripper_effort_nm=1.0,
            ),
        )
        self.runtime.gripper_stroke = 0.10
        self.runtime.gripper_requested = True
        self.backend.send_gripper_width = Mock()
        self.backend.disable_gripper = Mock()
        self.ipc.poll_gripper_target = lambda: ParallelVector2.from_values(self.stamp(), [0.04])
        self.ipc.publish_sent_width = Mock()
        self.ipc.publish_sent_joints = Mock()
        self.ipc.publish_training_gripper = Mock()
        actions = []
        self.ipc.publish_training_actions = lambda *row: actions.append((self.ipc.arm_mode, *row))
        parked_at = None

        def tick():
            nonlocal parked_at
            if self.ipc.arm_mode == 3 and self.stop.now > 0.3:
                self.ipc.modes = [5]
            if self.ipc.arm_mode == 0 and 5 in self.ipc.reported:
                if parked_at is None:
                    parked_at = self.stop.now
                if self.stop.now - parked_at >= 0.25:
                    self.stop.set()

        self.stop.on_wait = tick
        self.runtime.run()
        self.backend.disable_gripper.assert_called_once_with()
        following = [row for row in actions if row[0] == 3 and row[4]]
        park = [row for row in actions if row[0] == 5]
        hold = [row for row in actions if row[0] == 0 and row[1] > park[-1][1]]
        self.assertTrue(following)
        self.assertNotEqual(park[0][2], (0.0,) * 6)
        self.assertEqual(park[-1][2], (0.0,) * 6)
        self.assertTrue(all(row[3:] == (0.04, False) for row in park + hold))
        self.assertGreater(len(hold), 5)
        self.assertTrue(all(row[2] == (0.0,) * 6 for row in hold))
        action_gaps = (b[1] - a[1] for a, b in itertools.pairwise(following + park + hold))
        self.assertLess(max(action_gaps), 100_000)
        self.assertLess(self.ipc.publish_sent_joints.call_args.args[0], hold[0][1])
        self.assertLess(self.ipc.publish_sent_width.call_args.args[0], park[0][1])
        disabled_at, width, active = self.ipc.publish_training_gripper.call_args.args
        self.assertLessEqual(disabled_at, park[0][1])
        self.assertEqual((width, active), (0.04, False))

    def test_park_at_startup_never_moves(self):
        self.runtime.requested_mode = 0
        self.ipc.modes = [5]
        self.stop.on_wait = self.stop.set
        self.runtime.run()
        self.assertEqual(self.backend.calls, [])

    def test_plain_disable_during_park_aborts_before_home(self):
        sent = False

        def tick():
            nonlocal sent
            if self.ipc.arm_mode == 3 and not sent:
                self.ipc.modes = [5]
                sent = True
            elif self.runtime.requested_mode == 5 and self.stop.now > 0.8:
                self.ipc.modes = [0]

        self.stop.on_wait = tick
        with self.assertRaisesRegex(MotionError, "cancelled"):
            self.runtime.run()
        self.assertNotEqual(self.backend.positions, (0.0,) * 6)
        self.assertIn(("stop",), self.backend.calls)

    def test_disable_and_reentry_clear_goal_and_startup_history(self):
        entries = 0
        published_at = 0
        sent = False

        def publish(mode):
            nonlocal entries, published_at, sent
            if mode == 3:
                entries += 1
                published_at, sent = self.stop.now, False

        def tick():
            nonlocal sent
            if self.ipc.arm_mode == 3 and not sent:
                self.ipc.targets = (self.joint(0.01 if entries == 1 else -0.01), None)
                sent = True
            if self.ipc.arm_mode == 3 and self.stop.now - published_at > 0.5:
                if entries == 1:
                    self.ipc.modes = [0]
                else:
                    self.stop.set()
            elif entries == 1 and self.ipc.arm_mode == 0:
                self.ipc.targets = (self.joint(0.05), None)
                self.ipc.modes = [3]

        self.ipc.on_publish, self.stop.on_wait = publish, tick
        self.runtime.run()
        self.assertEqual(entries, 2)
        self.assertEqual(self.backend.calls.count(("js_mode",)), 2)
        self.assertEqual(
            self.runtime.controller.target_cache.goal,
            self.limits.quantize(tuple(q - 0.01 for q in self.initial)),
        )
        self.assertNotIn(("send", (0.0,) * 6), self.backend.calls)
        self.assertNotIn(("stop",), self.backend.calls)

    def test_timestamp_rejection_shape_validation_and_pose_priority(self):
        self.runtime.entry_us = self.stamp()
        good = self.joint(0.01)
        for stamp in (self.stamp() - 1, self.stamp() + 60_000, 0):
            bad = JointVector15()
            bad.timestamp_us, bad.len = stamp, 6
            self.ipc.targets = (bad, None)
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertIsNone(self.runtime.source(None))
        self.ipc.targets = (good, None)
        self.assertIsInstance(self.runtime.source(None), JointTarget)
        self.ipc.targets = (good, None)
        self.assertIsNone(self.runtime.source(None))  # replay
        self.stop.now += 0.3
        self.ipc.targets = (self.joint(0, stamp=good.timestamp_us), None)
        self.assertIsNone(self.runtime.source(None))  # age
        invalid = JointVector15.from_values(self.stamp(), [0.0] * 7)
        self.ipc.targets = (invalid, None)
        self.assertEqual(self.runtime.source(None).positions_rad, ())
        self.stop.now += 0.005
        pose = Pose7.from_values(self.stamp(), [0, 0, 0, 0, 0, 0, 1])
        self.ipc.targets = (self.joint(0), pose)
        self.assertIsInstance(self.runtime.source(None), PoseTarget)
        self.assertIsNone(self.runtime.source(None))  # both queues drained

    def test_invalid_target_preserves_cache_and_next_valid_target_is_accepted(self):
        phase = 0

        def tick():
            nonlocal phase
            if self.ipc.arm_mode == 3:
                phase += 1
                if phase == 1:
                    self.ipc.targets = (JointVector15.from_values(self.stamp(), [0] * 7), None)
                elif phase == 2:
                    self.ipc.targets = (self.joint(0.01), None)
                elif phase == 3:
                    malformed = self.joint(0)
                    malformed.values[0] = float("nan")
                    self.ipc.targets = (malformed, None)
                elif phase > 8:
                    self.stop.set()

        self.stop.on_wait = tick
        with contextlib.redirect_stderr(io.StringIO()):
            self.runtime.run()
        self.assertEqual(self.runtime.controller.target_cache.rejected_updates, 2)
        self.assertEqual(
            self.runtime.controller.target_cache.goal,
            self.limits.quantize(tuple(q + 0.01 for q in self.initial)),
        )

    def test_feedback_fault_or_unsupported_mode_after_js_stops_without_reset(self):
        for fault in ("feedback", "mode"):
            self.setUp()

            def tick(fault=fault):
                if self.ipc.arm_mode == 3:
                    if fault == "feedback":
                        self.backend.error = "stale feedback"
                    else:
                        self.ipc.modes = [2]

            self.stop.on_wait = tick
            with (
                self.subTest(fault=fault),
                self.assertRaisesRegex(RuntimeError, "JS stop requested"),
            ):
                self.runtime.run()
            self.assertEqual(self.backend.calls.count(("stop",)), 1)
            self.assertEqual(self.ipc.arm_mode, 0)
            self.assertEqual(self.backend.calls.count(("mode",)), 1)

    def test_disabled_motor_requires_explicit_enable_but_js_drift_is_not_a_gate(self):
        self.backend.enabled = (False,) * 6
        with self.assertRaisesRegex(MotionError, "--enable"):
            self.runtime.run()
        self.assertNotIn(("enable",), self.backend.calls)
        self.setUp()
        self.backend.js_drift = math.radians(0.6)
        self.stop.on_wait = lambda: self.stop.set() if self.ipc.arm_mode == 3 else None
        self.runtime.run()
        self.assertIn(3, self.ipc.reported)
        self.assertNotIn(("stop",), self.backend.calls)

    def test_cancel_during_takeover_does_not_report_following_or_send_a_target(self):
        self.stop.on_wait = lambda: self.ipc.modes.append(0)
        with self.assertRaisesRegex(MotionError, "cancelled"):
            self.runtime.run()
        self.assertNotIn(3, self.ipc.reported)
        self.assertNotIn(("js_mode",), self.backend.calls)

    def test_state_publication_stall_is_not_hidden_by_ipc_runtime(self):
        def publish_states():
            self.stop.now += 0.11
            return True

        self.pump.step.side_effect = publish_states
        with self.assertRaisesRegex(MotionError, "stalled.*JS stop requested"):
            self.runtime.run()
        self.assertEqual(self.backend.calls.count(("stop",)), 1)

    def test_exit_hold_failure_requests_stop_and_never_auto_resets(self):
        self.backend.can_mode = False
        with self.assertRaisesRegex(MotionError, "exit hold failed.*stop requested"):
            self.runtime._finish_hold()
        self.assertEqual(self.backend.calls, [("stop",)])
        self.backend.request_stop = Mock(side_effect=RuntimeError("transport unavailable"))
        with self.assertRaisesRegex(MotionError, "stop request failed.*transport unavailable"):
            self.runtime._finish_hold()

    def test_mode_publication_failure_does_not_hide_original_feedback_fault(self):
        def publish_mode(mode):
            if mode == 0 and ("js_mode",) in self.backend.calls:
                raise RuntimeError("mode publisher unavailable")

        self.ipc.on_publish = publish_mode
        self.stop.on_wait = lambda: (
            setattr(self.backend, "error", "stale CAN") if self.ipc.arm_mode == 3 else None
        )
        with self.assertRaisesRegex(RuntimeError, "stale CAN.*JS stop requested"):
            self.runtime.run()
        self.assertEqual(self.backend.calls.count(("stop",)), 1)

    def test_explicit_ordinary_j_and_enable_option_use_the_same_runtime(self):
        self.runtime.config = replace(
            self.runtime.config, motion=replace(self.runtime.config.motion, allow_enable=True)
        )
        self.backend.enabled = (False,) * 6
        from rollio_device_piper.controllers import create_arm_controller

        self.runtime.controller = create_arm_controller(
            self.backend, mode="move_j", clock=lambda: self.stop.now
        )
        self.stop.on_wait = lambda: self.stop.set() if self.stop.now > 0.4 else None
        self.runtime.run()
        self.assertIn(("enable",), self.backend.calls)
        self.assertNotIn(("js_mode",), self.backend.calls)

    @unittest.skipUnless(importlib.util.find_spec("pinocchio"), "requires Pinocchio")
    def test_end_pose_uses_real_ik_and_shared_cache_model(self):
        from rollio_device_piper.kinematics import PiperModel

        self.runtime.model = model = PiperModel()
        goal = model.end_effector_pose7(self.initial)
        goal[2] += 0.001
        offered = False

        def tick():
            nonlocal offered
            if self.ipc.arm_mode == 3 and not offered:
                self.ipc.targets = (None, Pose7.from_values(self.stamp(), goal))
                offered = True
            if self.stop.now > 3.8:
                self.stop.set()

        self.stop.on_wait = tick
        self.runtime.run()
        self.assertLess(
            self.runtime.controller.target_cache.last_ik.rotation_error_rad, math.radians(0.1)
        )
        self.assertEqual(
            self.runtime.last_summary["ipc_inputs"]["polled_latest_messages"]["end_pose"], 1
        )
        self.assertEqual(self.runtime.last_summary["target_cache"]["accepted_updates"], 1)
        self.assertEqual(
            self.runtime.last_summary["target_cache"]["ik_seed_rad"],
            self.limits.quantize(self.initial),
        )
        self.assertIs(self.runtime.controller.target_cache.model, model)
        self.assertLess(
            math.dist(model.end_effector_pose7(self.backend.positions)[:3], goal[:3]), 0.0001
        )

    @unittest.skipUnless(importlib.util.find_spec("pinocchio"), "requires Pinocchio")
    def test_summary_distinguishes_accepted_sent_ik_goal_from_unmoving_feedback(self):
        from rollio_device_piper.kinematics import PiperModel

        self.runtime.model = model = PiperModel()
        self.backend.follows = False
        goal = model.end_effector_pose7(self.initial)
        goal[2] += 0.001
        offered = False

        def tick():
            nonlocal offered
            if self.ipc.arm_mode == 3 and not offered:
                self.ipc.targets = (None, Pose7.from_values(self.stamp(), goal))
                offered = True
            if self.stop.now > 3.8:
                self.stop.set()

        self.stop.on_wait = tick
        with (
            patch.dict("os.environ", {"ROLLIO_PIPER_TRACE_TCP": "1"}),
            contextlib.redirect_stderr(io.StringIO()) as log,
        ):
            self.runtime.run()
        (trace,) = [
            json.loads(line.split(": ", 1)[1])
            for line in log.getvalue().splitlines()
            if line.startswith("PiPER TCP trace:")
        ]
        self.assertEqual(trace["requested_mm"], [round(v * 1000, 2) for v in goal[:3]])
        self.assertEqual(
            trace["feedback_fk_mm"],
            [round(v * 1000, 2) for v in model.end_effector_pose7(self.initial)[:3]],
        )
        self.assertNotEqual(trace["sent_fk_mm"], trace["feedback_fk_mm"])
        result = self.runtime.last_summary
        self.assertEqual(result["target_cache"]["accepted_updates"], 1)
        self.assertLess(result["target_cache"]["last_ik"]["position_error_m"], 0.0001)
        self.assertEqual(result["target_cache"]["last_requested_pose7"], tuple(goal))
        self.assertEqual(result["final_feedback_rad"], self.initial)
        self.assertNotEqual(result["last_following_command_rad"], self.initial)
        self.assertLess(
            math.dist(result["last_following_command_rad"], result["target_cache"]["goal_rad"]),
            1e-5,
        )
        self.assertAlmostEqual(result["final_requested_position_error_m"], 0.001)
        self.assertGreater(max(map(abs, result["final_goal_error_rad"])), 0)
        # Exit's measured hold must not overwrite the recorded following target.
        self.assertEqual(self.backend.calls[-1], ("send", self.limits.quantize(self.initial)))
        self.assertNotEqual(result["last_following_command_rad"], self.backend.calls[-1][1])


class LifecycleHomeTests(unittest.TestCase):
    setUp = CommandRuntimeTests.setUp

    def configure(self, **options):
        self.runtime.config = replace(
            self.runtime.config, motion=replace(self.runtime.config.motion, **options)
        )

    def test_startup_returns_home_before_disabled_and_discards_follow_request(self):
        self.configure(home_on_start=True)
        self.runtime.requested_mode = 0
        self.ipc.modes = [3]
        self.ipc.on_publish = lambda mode: self.stop.set() if mode == 0 else None
        self.runtime.run()
        self.assertEqual(self.ipc.reported, [5, 0, 0])
        self.assertEqual(self.backend.positions, (0.0,) * 6)
        self.assertEqual(self.runtime.home_summaries["startup"]["target_rad"], (0.0,) * 6)
        self.assertEqual(self.ipc.modes, [])
        self.assertNotIn(("enable",), self.backend.calls)

    def test_orderly_signal_during_following_returns_home(self):
        self.configure(home_on_exit=True)
        signalled = False

        def tick():
            nonlocal signalled
            if self.ipc.arm_mode == 3 and not signalled:
                self.stop.set()
                signalled = True

        self.stop.on_wait = tick
        self.runtime.run()
        self.assertEqual(self.backend.positions, (0.0,) * 6)
        self.assertEqual(self.ipc.reported[-2:], [5, 0])
        self.assertIn("shutdown", self.runtime.home_summaries)
        self.assertEqual(
            self.runtime.last_summary["final_feedback_rad"], self.limits.quantize(self.initial)
        )
        self.assertEqual(self.backend.calls.count(("js_mode",)), 2)
        self.assertNotIn(("stop",), self.backend.calls)

    def test_fault_shutdown_from_idle_skips_automatic_home(self):
        self.configure(home_on_exit=True)
        self.runtime.requested_mode = 0
        self.ipc.shutdown = True
        self.ipc.fault_shutdown = True
        self.runtime.run()
        self.assertNotIn("shutdown", self.runtime.home_summaries)
        self.assertEqual(self.backend.calls, [])

    def test_ipc_shutdown_from_idle_still_returns_home(self):
        self.configure(home_on_exit=True)
        self.runtime.requested_mode = 0
        self.ipc.shutdown = True
        self.runtime.run()
        self.assertEqual(self.backend.positions, (0.0,) * 6)
        self.pump.step.assert_called_with(ignore_shutdown=True)
        self.assertNotIn(3, self.ipc.reported)

    def test_fault_during_following_skips_automatic_home(self):
        self.configure(home_on_exit=True)
        self.stop.on_wait = lambda: (
            setattr(self.backend, "error", "stale CAN") if self.ipc.arm_mode == 3 else None
        )
        with self.assertRaisesRegex(RuntimeError, "stale CAN"):
            self.runtime.run()
        self.assertEqual(self.runtime.home_summaries, {})
        self.assertNotIn(5, self.ipc.reported)

    def test_second_signal_cancels_shutdown_home(self):
        self.configure(home_on_exit=True)
        self.runtime.requested_mode = 0
        self.ipc.shutdown = True
        self.stop.on_wait = self.stop.set
        with self.assertRaisesRegex(MotionError, "cancelled"):
            self.runtime.run()
        self.assertNotEqual(self.backend.positions, (0.0,) * 6)
        self.assertIn(("stop",), self.backend.calls)
        self.assertNotIn("shutdown", self.runtime.home_summaries)

    def test_startup_obeys_existing_enable_permission(self):
        self.configure(home_on_start=True)
        self.backend.enabled = (False,) * 6
        with self.assertRaisesRegex(MotionError, "--enable"):
            self.runtime.run()
        self.assertNotIn(("enable",), self.backend.calls)
        self.assertEqual(self.runtime.home_summaries, {})

    def use_outside_j2_j3(self):
        self.runtime.limits = replace(
            self.limits,
            minimum=(-2.0, 0.0, -2.0, -2.0, -2.0, -2.0),
            maximum=(2.0, 2.0, 0.0, 2.0, 2.0, 2.0),
        )
        self.backend.positions = tuple(
            map(math.radians, (0.565, -2.089, 2.104, -4.15, 23.358, 0.0))
        )

    def test_startup_home_accepts_outside_feedback_and_returns_smoothly(self):
        self.use_outside_j2_j3()
        self.configure(home_on_start=True)
        self.runtime.requested_mode = 0
        self.ipc.on_publish = lambda mode: self.stop.set() if mode == 0 else None
        self.runtime.run()
        self.assertEqual(self.backend.positions, (0.0,) * 6)
        commands = [call[1] for call in self.backend.calls if call[0] == "send"]
        self.assertEqual(commands[0][1], 0)
        self.assertEqual(commands[0][2], 0)
        for before, after in itertools.pairwise(commands):
            self.assertGreaterEqual(after[1], before[1])
            self.assertLessEqual(after[2], before[2])
            self.assertLessEqual(
                max(abs(a - b) for a, b in zip(before, after, strict=True)), math.radians(7)
            )
        for command in commands:
            self.runtime.limits.check(command)

    def test_shutdown_home_also_accepts_outside_feedback(self):
        self.use_outside_j2_j3()
        self.configure(home_on_exit=True)
        self.runtime.requested_mode = 0
        self.ipc.shutdown = True
        self.runtime.run()
        self.assertEqual(self.backend.positions, (0.0,) * 6)

    def test_startup_enables_disabled_motors_with_outside_feedback_then_homes(self):
        self.use_outside_j2_j3()
        self.backend.enabled = (False,) * 6
        self.configure(home_on_start=True, allow_enable=True)
        self.runtime.requested_mode = 0
        self.ipc.on_publish = lambda mode: self.stop.set() if mode == 0 else None
        self.runtime.run()
        self.assertIn(("enable",), self.backend.calls)
        self.assertEqual(self.backend.positions, (0.0,) * 6)
        self.assertEqual(self.ipc.reported[-1], 0)

    def test_home_still_rejects_invalid_final_target_before_sending(self):
        self.use_outside_j2_j3()
        with self.assertRaisesRegex(MotionError, "outside"):
            self.runtime.controller.return_home(
                self.runtime.limits, (0, -0.1, 0, 0, 0, 0), self.stop, takeover=True
            )
        self.assertEqual(self.backend.calls, [])

    def test_zero_home_residual_enters_following_without_extra_entry_move(self):
        self.use_outside_j2_j3()
        self.backend.positions = tuple(map(math.radians, (0.119, -0.176, 0.210, 0, 0, 0)))
        self.backend.follows = False
        self.ipc.on_publish = lambda mode: self.stop.set() if mode == 3 else None
        self.runtime.run()
        self.assertIn(3, self.ipc.reported)
        for call in self.backend.calls:
            if call[0] == "send":
                self.runtime.limits.check(call[1])
                self.assertEqual(call[1][1:3], (0.0, 0.0))
        self.assertNotIn(("stop",), self.backend.calls)

    def test_feedback_overshoot_during_following_does_not_stop_or_escape_in_targets(self):
        self.runtime.limits = replace(self.limits, minimum=(-2,) * 4 + (math.radians(-70), -2))
        self.backend.positions = (0,) * 6
        self.backend.follows = False

        def tick():
            if self.ipc.arm_mode == 3:
                self.backend.positions = (0, 0, 0, 0, math.radians(-70.072), 0)
                self.ipc.targets = (
                    JointVector15.from_values(
                        round((1000 + self.stop.now) * 1e6), [0, 0, 0, 0, math.radians(-80), 0]
                    ),
                    None,
                )
            if self.stop.now > 0.8:
                self.stop.set()

        self.stop.on_wait = tick
        self.runtime.run()
        self.assertIn(3, self.ipc.reported)
        self.assertNotIn(("stop",), self.backend.calls)
        self.assertLess(self.backend.positions[4], self.runtime.limits.minimum[4])
        self.assertAlmostEqual(self.runtime.controller.target_cache.goal[4], math.radians(-70))
        for call in self.backend.calls:
            if call[0] == "send":
                self.runtime.limits.check(call[1])

    def test_park_from_outside_feedback_still_returns_home(self):
        self.use_outside_j2_j3()
        sent = False

        def tick():
            nonlocal sent
            if self.ipc.arm_mode == 3 and not sent:
                self.backend.positions = (0, -0.001, 0.001, 0, 0, 0)
                self.ipc.modes = [5]
                sent = True
            elif sent and self.ipc.arm_mode == 0:
                self.stop.set()

        self.stop.on_wait = tick
        self.runtime.run()
        self.assertIn(5, self.ipc.reported)
        self.assertEqual(self.backend.positions, (0,) * 6)
        self.assertNotIn(("stop",), self.backend.calls)
        for call in self.backend.calls:
            if call[0] == "send":
                self.runtime.limits.check(call[1])


class MotionLifecycleTests(unittest.TestCase):
    def test_missing_saved_report_rejects_before_ipc_and_can(self):
        with (
            patch("rollio_device_piper.ipc.transport.MotionIpc") as ipc,
            patch("rollio_device_piper.command_runtime._motion_session") as session,
            self.assertRaises(OSError),
        ):
            run_motion_device(command_config(report="/nonexistent/piper-report.json"))
        ipc.assert_not_called()
        session.assert_not_called()

    def test_configured_aperture_must_match_reviewed_parameter(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "report.json"
            report = device_report()
            report["gripper"] = {"max_stroke_m": 0.07}
            path.write_text(json.dumps(report))
            config = command_config(report=str(path))
            config = replace(
                config,
                motion=replace(config.motion, gripper_effort_nm=1.0, gripper_max_width_m=0.1),
                gripper=ChannelConfig("gripper", 1, ("parallel_position",), 200, "disabled"),
            )
            with (
                patch("rollio_device_piper.ipc.transport.MotionIpc") as ipc,
                patch("rollio_device_piper.command_runtime._motion_session") as session,
                self.assertRaisesRegex(MotionError, "differs from reviewed max_range_config"),
            ):
                run_motion_device(config)
            ipc.assert_not_called()
            session.assert_not_called()

    def test_shared_session_and_cleanup_on_shutdown_or_live_report_failure(self):
        for fail in (False, True):
            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "report.json"
                path.write_text(json.dumps(device_report()))
                config = command_config(report=str(path))
                stop = RuntimeStop()
                backend = JSFakeBackend(stop)
                ipc = FakeMotionIpc()
                ipc.shutdown = True
                ipc.close = Mock()
                with (
                    patch("rollio_device_piper.ipc.transport.MotionIpc", return_value=ipc),
                    patch("rollio_device_piper.kinematics.PiperModel"),
                    patch("rollio_device_piper.command_runtime._wait_feedback"),
                    patch("rollio_device_piper.command_runtime._motion_session") as session,
                ):
                    manager = session.return_value
                    if fail:
                        manager.__enter__.side_effect = MotionError("live limits differ")
                        with self.assertRaisesRegex(MotionError, "limits differ"):
                            run_motion_device(config)
                    else:
                        manager.__enter__.return_value = (
                            backend,
                            JointLimits.from_report(device_report(), "can0"),
                            stop,
                        )
                        self.assertEqual(run_motion_device(config), 0)
                        manager.__exit__.assert_called_once()
                    session.assert_called_once_with(
                        "can0",
                        JointLimits.from_report(device_report(), "can0"),
                        gripper_stroke=None,
                    )
                ipc.close.assert_called_once()
