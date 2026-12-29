"""Local RTC client tests using mock policy and Rollio connections."""

import asyncio
from contextlib import ExitStack, redirect_stderr, redirect_stdout
import io
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, Mock, patch

import numpy as np

from scripts import run_piper_pi05_rtc_client as rtc


def rtc_reply(actions, payload, *, hard=False):
    request = payload["rtc"]
    delay = request["inference_delay"]
    return {
        "actions": actions,
        "rtc_status": {
            "roundtrip_passed": True,
            "hard_prefix_lock": hard,
            "prefix_conditioning": "flow-bridge-v1" if hard else "soft-vjp-v1",
            "inference_delay": delay,
            "execution_horizon": request["execution_horizon"],
            "prefix_length": len(request["previous_actions"]),
            "locked_steps": delay if hard else 0,
        },
    }


class ArgumentTests(unittest.TestCase):
    def test_defaults_and_sync_mode(self):
        defaults = rtc.parse_args([])
        self.assertFalse(defaults.no_rtc)
        self.assertFalse(defaults.execute)
        self.assertFalse(defaults.async_blend)
        self.assertEqual(defaults.infer_timeout, 8.0)
        self.assertEqual(defaults.delay_margin_ticks, 1)
        self.assertEqual(defaults.delay_window, 10)
        self.assertIsNone(defaults.execute_steps)
        self.assertIsNone(defaults.initial_delay)
        self.assertEqual(defaults.chunk_blend_steps, 4)
        self.assertEqual(defaults.rtc_c2_acceleration, 3.0)
        self.assertEqual(defaults.rtc_c2_gripper_speed, 0.25)
        self.assertIsNone(defaults.rtc_c2_gripper_acceleration)
        self.assertEqual(defaults.rtc_c2_smooth_max_rad, 0.005)
        self.assertAlmostEqual(defaults.max_overlap_error_rad, math.radians(10.0))
        self.assertEqual(defaults.max_recovery_attempts, 3)
        self.assertAlmostEqual(defaults.tracking_lag_hold_rad, 0.20)
        self.assertFalse(defaults.skip_rtc_warmup)
        self.assertFalse(defaults.require_hard_lock)
        self.assertTrue(rtc.parse_args(["--require-hard-lock"]).require_hard_lock)
        self.assertEqual(rtc.parse_args(["--action-horizon", "30", "--initial-delay", "22"]).initial_delay, 22)
        self.assertEqual(rtc._resolve_execute_steps(defaults, 30), 8)
        self.assertEqual(rtc._resolve_execute_steps(defaults, 50), 25)
        self.assertEqual(defaults.jpeg_quality, 85)
        self.assertTrue(defaults.open_grippers_on_start)
        self.assertFalse(rtc.parse_args(["--no-open-grippers-on-start"]).open_grippers_on_start)
        self.assertEqual(defaults.sync_settle_ticks, 5)
        self.assertEqual(defaults.sync_tracking_tolerance_rad, defaults.tracking_lag_hold_rad)
        self.assertEqual(defaults.sync_settle_velocity_rad_s, 0.10)
        self.assertEqual(defaults.sync_follow_timeout, 5.0)
        self.assertEqual(defaults.max_joint_step_rad, 0.045)
        self.assertEqual(defaults.log_dir, Path(__file__).resolve().parents[2] / "output/infer_logs")
        self.assertFalse(defaults.no_log_file)
        self.assertEqual(rtc.parse_args(["--execute-steps", "29"]).execute_steps, 29)
        sync = rtc.parse_args(["--no-rtc", "--execute-steps", "30", "--infer-timeout", "1.25"])
        self.assertTrue(sync.no_rtc)
        self.assertEqual(sync.execute_steps, rtc.HORIZON)
        self.assertEqual(sync.infer_timeout, 1.25)
        self.assertEqual(rtc._resolve_execute_steps(rtc.parse_args(["--no-rtc"]), 30), 10)
        async_blend = rtc.parse_args(["--async-blend", "--execute-steps", "29", "--chunk-blend-steps", "0"])
        self.assertTrue(async_blend.async_blend)
        self.assertEqual(async_blend.chunk_blend_steps, 0)

    def test_invalid_execution_steps_and_timeout(self):
        cases = [
            (["--execute-steps", "0"], "[1, 29]"),
            (["--execute-steps", "30"], "[1, 29]"),
            (["--action-horizon", "50", "--execute-steps", "50"], "[1, 49]"),
            (["--action-horizon", "1"], "--action-horizon must be >= 2"),
            (["--action-horizon", "30", "--initial-delay", "23"], "violates d <= horizon - s_min (22)"),
            (["--initial-delay", "-1"], "must be >= 0"),
            (["--no-rtc", "--execute-steps", "0"], "[1, 30]"),
            (["--no-rtc", "--execute-steps", "31"], "[1, 30]"),
            (["--no-rtc", "--action-horizon", "50", "--execute-steps", "51"], "[1, 50]"),
            (["--async-blend", "--execute-steps", "30"], "[1, 29]"),
            (["--async-blend", "--no-rtc"], "not allowed with argument"),
            (["--delay-margin-ticks", "-1"], "must be >= 0"),
            (["--delay-window", "0"], "must be >= 1"),
            (["--chunk-blend-steps", "-1"], "must be >= 0"),
            (["--sync-settle-ticks", "-1"], "must be >= 0"),
            (["--max-recovery-attempts", "-1"], "must be >= 0"),
            (["--tracking-lag-hold-rad", "-0.1"], "must be finite >= 0"),
        ]
        cases.extend((["--infer-timeout", value], "finite number > 0") for value in ("0", "-1", "nan", "inf"))
        cases.append((["--max-overlap-error-rad", "0"], "must be finite > 0"))
        for option in ("--sync-tracking-tolerance-rad", "--sync-settle-velocity-rad-s", "--sync-follow-timeout"):
            cases.extend(([option, value], "must be finite > 0") for value in ("0", "-1", "nan", "inf"))
        for argv, error in cases:
            with self.subTest(argv=argv), redirect_stderr(io.StringIO()) as output, self.assertRaises(SystemExit) as exc:
                rtc.parse_args(argv)
            self.assertEqual(exc.exception.code, 2)
            self.assertIn(error, output.getvalue())

    def test_explicit_action_horizon_50_bounds(self):
        rtc_50 = rtc.parse_args(["--action-horizon", "50", "--execute-steps", "49"])
        self.assertEqual((rtc_50.action_horizon, rtc_50.execute_steps), (50, 49))
        sync_50 = rtc.parse_args(["--no-rtc", "--action-horizon", "50", "--execute-steps", "50"])
        self.assertEqual((sync_50.action_horizon, sync_50.execute_steps), (50, 50))

    def test_resolve_server_horizon_auto_and_mismatch(self):
        self.assertEqual(rtc._resolve_server_horizon({"action_horizon": 50}), 50)
        self.assertEqual(rtc._resolve_server_horizon({"piper_rtc": {"horizon": 50}}), 50)
        self.assertEqual(rtc._resolve_server_horizon({}, requested_horizon=None), rtc.HORIZON)
        with self.assertRaisesRegex(RuntimeError, "Requested --action-horizon 50.*action_horizon=30"):
            rtc._resolve_server_horizon({"action_horizon": 30}, requested_horizon=50)
        with self.assertRaisesRegex(RuntimeError, "invalid action_horizon=1"):
            rtc._resolve_server_horizon({"action_horizon": 1}, no_rtc=False)

    def test_handshake_checks_capabilities_by_mode_and_hard_lock_requirement(self):
        old_proto = {"piper_rtc": {"protocol_version": 2, "supports_jpeg_images": True}}
        with self.assertRaisesRegex(RuntimeError, "Guided RTC v3"):
            rtc._get_rtc_metadata(old_proto, no_rtc=False)
        supported = rtc._get_rtc_metadata(old_proto, no_rtc=True)
        self.assertEqual(rtc._resolve_wire_image_encoding("jpeg224", supported), "jpeg224")
        with redirect_stdout(io.StringIO()):
            self.assertEqual(rtc._resolve_wire_image_encoding("jpeg224", rtc._get_rtc_metadata({}, True)), "raw")

        soft_meta = {"piper_rtc": {"protocol_version": 3, "prefix_conditioning": "soft-vjp-v1", "hard_prefix_lock": False}}
        with self.assertRaisesRegex(RuntimeError, "require-hard-lock"):
            rtc._get_rtc_metadata(soft_meta, no_rtc=False, require_hard_lock=True)
        self.assertIs(
            rtc._uses_hard_prefix_lock(rtc._get_rtc_metadata(soft_meta, no_rtc=False)),
            False,
        )
        hard_meta = {"piper_rtc": {"protocol_version": 3, "prefix_conditioning": "flow-bridge-v1", "hard_prefix_lock": True}}
        self.assertIs(rtc._uses_hard_prefix_lock(rtc._get_rtc_metadata(hard_meta, no_rtc=False)), True)


class FallbackTransitionTests(unittest.TestCase):
    def test_cosine_spreads_ten_degree_cliff_without_mixing_grippers(self):
        d, k = 8, 6
        old = np.zeros((d + 2, rtc.ACTION_DIM))
        old[:, rtc.GRIPPER_INDICES] = .08
        new = np.zeros((rtc.HORIZON, rtc.ACTION_DIM))
        new[d:, rtc.ARM_INDICES] = np.deg2rad(10.0)
        new[:, rtc.GRIPPER_INDICES] = np.linspace(.05, 0, rtc.HORIZON)[:, None]
        original = new.copy()
        old_original = old.copy()
        out = rtc._blend_chunk_arm_transition(new, old, d, k)
        weights = (1 - np.cos(np.pi * np.arange(1, k + 1) / (k + 1))) / 2
        np.testing.assert_allclose(np.rad2deg(out[d:d + k, 0]), 10 * weights)
        self.assertLess(np.rad2deg(np.max(np.abs(np.diff(out[:, 0])))), 2.3)
        np.testing.assert_array_equal(out[:d], new[:d])
        np.testing.assert_array_equal(out[d + k:], new[d + k:])
        np.testing.assert_array_equal(out[:, rtc.GRIPPER_INDICES], new[:, rtc.GRIPPER_INDICES])
        np.testing.assert_array_equal(new, original)
        np.testing.assert_array_equal(old, old_original)

    def test_blend_uses_actual_horizon_and_copies_on_noop(self):
        new = np.ones((50, rtc.ACTION_DIM))
        old = np.zeros((1, rtc.ACTION_DIM))
        for suffix, start, steps in ((old, 0, 0), (old[:0], 0, 6), (old, 50, 6)):
            result = rtc._blend_chunk_arm_transition(new, suffix, start, steps)
            np.testing.assert_array_equal(result, new)
            self.assertFalse(np.shares_memory(result, new))
        result = rtc._blend_chunk_arm_transition(new, old, 49, 6)
        np.testing.assert_allclose(result[49, rtc.ARM_INDICES], .5)
        np.testing.assert_allclose(result[49, rtc.GRIPPER_INDICES], 1.0)


class SyncFeedbackTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.now = 0.0
        self.addCleanup(patch.stopall)
        patch.object(rtc, "time", SimpleNamespace(monotonic=lambda: self.now)).start()
        self.state = np.zeros(rtc.ACTION_DIM, dtype=np.float32)
        self.state[list(rtc.GRIPPER_INDICES)] = .028  # Contact can keep a closed gripper open.
        self.actions = np.zeros((rtc.HORIZON, rtc.ACTION_DIM), dtype=np.float32)
        self.infer = AsyncMock(side_effect=lambda obs: ({"actions": self.actions.copy()}, 0., 250.))
        self.log = SimpleNamespace(event=Mock())

    def runner(self, *argv, steps=2):
        mode = [] if "--dry-run" in argv else ["--execute"]
        return rtc._SyncRunner(
            rtc.parse_args(["--no-rtc", *mode, "--ramp-steps", "0", "--max-joint-step-rad", ".03", *argv]),
            horizon=rtc.HORIZON, execute_steps=steps, infer_chunk=self.infer,
            run_log=self.log, print_line=Mock(),
        )

    async def step(self, runner, tick):
        self.now = tick / 30.
        return await runner.step(tick, self.state, {"state": self.state, "frame": np.array([tick])})

    async def test_sync_replans_after_five_stable_ticks_with_wrist_offset(self):
        self.actions[:, 4] = -.995421
        self.state[4] = -.962444
        runner = self.runner("--max-joint-step-rad", ".045", steps=1)
        self.assertIsNone((await self.step(runner, 0))[-1])
        self.assertEqual(runner.cursor, 1)
        self.assertEqual((runner.settle_tolerance_rad, runner.retry_drift_rad), (.10, .03))
        for tick in range(1, 6):
            self.assertEqual((await self.step(runner, tick))[-1], "sync_hold")
        self.assertEqual(self.infer.await_count, 1)
        await self.step(runner, 6)
        self.assertEqual(self.infer.await_count, 2)

    async def test_sync_settle_rejects_static_error_above_limit(self):
        runner = self.runner(steps=1)
        await self.step(runner, 0)
        self.state[4] = .101
        for tick in range(1, 9):
            self.assertEqual((await self.step(runner, tick))[-1], "sync_hold")
        with self.assertRaisesRegex(TimeoutError, "settling.*error=0.1010/0.1 rad"):
            await self.step(runner, 151)
        self.assertEqual(self.infer.await_count, 1)

    async def test_sync_rest_checks_respect_stricter_tracking_override(self):
        runner = self.runner("--sync-tracking-tolerance-rad", ".02")
        self.assertEqual((runner.settle_tolerance_rad, runner.retry_drift_rad), (.02, .02))

    async def test_sync_holds_above_rtc_threshold_and_resumes_below_it(self):
        runner = self.runner()
        await self.step(runner, 0)
        self.state[4] = .201
        self.assertEqual((await self.step(runner, 1))[-1], "sync_follow")
        self.assertEqual(runner.cursor, 1)
        self.state[4] = .199
        self.assertIsNone((await self.step(runner, 2))[-1])
        self.assertEqual(runner.cursor, 2)

    async def test_clipped_row_is_repeated_and_command_freezes_when_robot_lags(self):
        self.actions[:, 0] = .12
        self.actions[1, 0] = .13
        runner = self.runner("--sync-tracking-tolerance-rad", ".03")
        for tick, expected in ((0, .03), (1, .06), (2, .06)):
            _, cmd, _, row, reason = await self.step(runner, tick)
            self.assertAlmostEqual(cmd[0], expected)
            self.assertEqual((row, runner.cursor, reason), (0, 0, "sync_follow"))
        self.state[0] = .06
        await self.step(runner, 3)
        self.assertEqual(runner.cursor, 0)
        self.state[0] = .10
        _, cmd, _, row, _ = await self.step(runner, 4)
        self.assertEqual((row, runner.cursor), (0, 1))
        self.assertAlmostEqual(cmd[0], .12)
        self.state[0] = .12
        await self.step(runner, 5)
        self.assertEqual(runner.cursor, 2)
        self.assertEqual(self.infer.await_count, 1)
        self.assertEqual(cmd[6], 0.)  # Gripper feedback never blocks on object contact.

    async def test_replan_waits_for_low_speed_and_consecutive_settled_snapshots(self):
        self.actions[:, 0] = .02
        runner = self.runner("--sync-settle-ticks", "2", steps=1)
        await self.step(runner, 0)
        self.state[0] = .02
        for tick in (1, 2, 3):
            _, cmd, _, row, reason = await self.step(runner, tick)
            self.assertEqual((row, reason), (None, "sync_hold"))
            self.assertAlmostEqual(cmd[0], .02)
            self.assertEqual(cmd[6], 0.)
        # A new movement resets the consecutive low-speed count, even within position tolerance.
        self.state[0] = .025
        await self.step(runner, 4)
        self.assertEqual(runner.settled_ticks, 0)
        for tick in (5, 6):
            await self.step(runner, tick)
        self.assertEqual(self.infer.await_count, 1)
        await self.step(runner, 7)
        self.assertEqual(self.infer.await_count, 2)
        request = self.infer.await_args.args[0]
        self.assertNotIn("rtc", request)
        self.assertAlmostEqual(request["state"][0], .025)
        np.testing.assert_array_equal(request["frame"], [7])

    async def test_following_timeout_does_not_send_another_chunk(self):
        self.actions[:, 0] = .5
        runner = self.runner("--sync-follow-timeout", "1")
        await self.step(runner, 0)
        with self.assertRaisesRegex(TimeoutError, "following.*chunk=0, row=0"):
            await self.step(runner, 31)
        self.assertEqual(self.infer.await_count, 1)

    async def test_settling_timeout_keeps_fixed_target_and_gripper_command(self):
        self.actions[:, 0] = .02
        runner = self.runner("--sync-follow-timeout", "1", steps=1)
        await self.step(runner, 0)
        self.state[0] = -.04
        _, cmd, _, _, reason = await self.step(runner, 1)
        self.assertEqual(reason, "sync_hold")
        self.assertAlmostEqual(cmd[0], .02)
        self.assertEqual(cmd[6], 0.)
        with self.assertRaisesRegex(TimeoutError, "settling"):
            await self.step(runner, 31)
        self.assertEqual(self.infer.await_count, 1)

    async def test_inference_wait_does_not_consume_following_timeout(self):
        async def slow_infer(obs):
            self.now += 2.
            return {"actions": self.actions.copy()}, 0., 2000.
        self.infer.side_effect = slow_infer
        self.actions[:, 0] = .1
        runner = self.runner("--sync-follow-timeout", "1")
        await self.step(runner, 0)
        self.assertEqual(runner.wait_started, 2.)

    async def test_dry_run_advances_without_hardware_feedback_and_clips_physical_bounds(self):
        self.actions[:, 0] = .05
        self.actions[:, 2] = 100.
        self.actions[:, 6] = -1.
        self.actions[:, 13] = 1.
        runner = self.runner("--dry-run", "--sync-settle-ticks", "0", steps=rtc.HORIZON)
        # First target needs two command ticks even in a dry-run; subsequent rows are retained.
        await self.step(runner, 0)
        self.assertEqual(runner.cursor, 0)
        await self.step(runner, 1)
        self.assertEqual(runner.cursor, 1)
        for tick in range(2, rtc.HORIZON + 1):
            await self.step(runner, tick)
        self.assertEqual((runner.cursor, self.infer.await_count), (rtc.HORIZON, 1))
        self.assertEqual(runner.prev_cmd[2], 0.)
        self.assertEqual(runner.prev_cmd[6], 0.)
        self.assertAlmostEqual(runner.prev_cmd[13], .1)
        await self.step(runner, rtc.HORIZON + 1)
        self.assertEqual(self.infer.await_count, 2)


class RtcCalibrationTests(unittest.IsolatedAsyncioTestCase):
    async def test_verify_rtc_reply_checks_contract_and_prefix_lock(self):
        suffix = np.zeros((20, rtc.ACTION_DIM), dtype=np.float32)
        actions = np.zeros((30, rtc.ACTION_DIM), dtype=np.float32)
        ok_reply = {
            "actions": actions,
            "rtc_status": {
                "roundtrip_passed": True,
                "inference_delay": 6,
                "execution_horizon": 10,
                "prefix_length": 20,
                "locked_steps": 6,
                "hard_prefix_lock": True,
                "prefix_conditioning": "flow-bridge-v1",
            },
        }
        hard, err = rtc._verify_rtc_reply(
            ok_reply, expected_delay=6, expected_s=10, previous_suffix=suffix, actions=actions, hard_required=True
        )
        self.assertTrue(hard)
        self.assertEqual(err, 0.0)
        for field in ("inference_delay", "execution_horizon", "prefix_length", "locked_steps"):
            with self.subTest(missing_field=field):
                status = ok_reply["rtc_status"].copy()
                del status[field]
                with self.assertRaisesRegex(RuntimeError, field):
                    rtc._verify_rtc_reply(
                        {"rtc_status": status}, expected_delay=6, expected_s=10,
                        previous_suffix=suffix, actions=actions, hard_required=True,
                    )

        bad_delay = {"actions": actions, "rtc_status": {**ok_reply["rtc_status"], "inference_delay": 5}}
        with self.assertRaisesRegex(RuntimeError, "inference_delay=5"):
            rtc._verify_rtc_reply(
                bad_delay, expected_delay=6, expected_s=10, previous_suffix=suffix, actions=actions, hard_required=True
            )

        soft_reply = {"actions": actions, "rtc_status": {**ok_reply["rtc_status"], "hard_prefix_lock": False}}
        with self.assertRaisesRegex(RuntimeError, "dropped hard prefix lock"):
            rtc._verify_rtc_reply(
                soft_reply, expected_delay=6, expected_s=10, previous_suffix=suffix, actions=actions, hard_required=True
            )

    async def test_calibrate_rtc_delay_runs_warmup_probes_and_clamps_slow_startup_prefix(self):
        actions = np.zeros((30, rtc.ACTION_DIM), dtype=np.float32)
        calls = []

        async def infer_chunk(payload):
            calls.append(payload)
            if len(calls) == 1:
                return {"actions": actions}, 5.0, 200.0
            rtts = (5.0, 250.0) if len(calls) == 2 else (5.0, 820.0)
            return rtc_reply(actions, payload), *rtts

        args = rtc.parse_args([])
        lines = []
        d_init, nominal = await rtc._calibrate_rtc_delay(args, infer_chunk, 30, 10, True, lines.append)
        # Warmup sends 1 cold probe + 1 compile probe + 2 timed probes = 4 calls.
        self.assertEqual(len(calls), 4)
        self.assertNotIn("rtc", calls[0])
        self.assertIn("rtc", calls[1])
        self.assertIn("rtc", calls[2])
        self.assertIn("rtc", calls[3])
        # ceil((825ms + 20ms) * 30) = 26, capped at H - s_min = 20.
        self.assertEqual(nominal, 26)
        self.assertEqual(d_init, 20)
        self.assertIn("over-window -> clamped", lines[-1])


class ImageTests(unittest.IsolatedAsyncioTestCase):
    def test_backend_selection_and_pyav_warning(self):
        pillow, opencv, pyav = object(), object(), object()
        self.addCleanup(rtc._load_image_backend.cache_clear)
        for pil_module, cv2_module, expected in (
            (SimpleNamespace(Image=pillow), opencv, ("pillow", pillow)),
            (None, opencv, ("cv2", opencv)),
            (None, None, ("pyav", pyav)),
        ):
            with self.subTest(expected=expected[0]), patch.dict(sys.modules, {"PIL": pil_module, "cv2": cv2_module, "av": pyav}):
                rtc._load_image_backend.cache_clear()
                self.assertEqual(rtc._load_image_backend(), expected)
                with redirect_stdout(io.StringIO()) as output:
                    rtc._log_wire_image_encoding("jpeg224", 92)
                self.assertIn(f"backend={expected[0]}", output.getvalue())
                self.assertEqual("WARNING" in output.getvalue(), expected[0] == "pyav")
                if expected[0] == "pyav":
                    self.assertIn("--with pillow", output.getvalue())
                    self.assertIn("25–35 ms", output.getvalue())

        with patch.object(rtc, "_load_image_backend", side_effect=AssertionError), redirect_stdout(io.StringIO()) as output:
            rtc._log_wire_image_encoding("raw", 92)
        self.assertIn("backend=raw", output.getvalue())

    async def test_encodes_jpeg_off_event_loop_from_independent_arrays(self):
        frame = np.full((18, 40, 3), 32, dtype=np.uint8)
        key = rtc.CAMERA_OBS_KEYS["third_person"]
        original = {"state": np.zeros(rtc.ACTION_DIM), key: frame}
        wire_input = rtc._snapshot_wire_input(original)
        original["state"][0] = 7
        frame.fill(255)
        loop_thread = threading.get_ident()
        encode = rtc._prepare_wire_obs

        def prepare(obs, image_encoding, jpeg_quality):
            self.assertNotEqual(threading.get_ident(), loop_thread)
            self.assertTrue(np.all(obs[key] == 32))
            self.assertEqual(obs["state"][0], 0)
            return encode(obs, image_encoding, jpeg_quality)

        client = SimpleNamespace(infer=AsyncMock(return_value=({}, 10.0)))
        with patch.object(rtc, "_prepare_wire_obs", side_effect=prepare):
            _, encode_ms, rtt_ms = await rtc._infer_wire_observation(client, wire_input, "jpeg224", 92, 1.5)
        payload = client.infer.await_args.args[0]
        self.assertTrue(payload[key].startswith(b"\xff\xd8"))
        self.assertTrue(payload[key].endswith(b"\xff\xd9"))
        self.assertIsInstance(original[key], np.ndarray)
        self.assertGreater(encode_ms, 0)
        self.assertEqual(rtt_ms, 10.0)
        self.assertEqual(client.infer.await_args.kwargs, {"timeout_s": 1.5})
        backend = rtc._load_image_backend()[0]
        with redirect_stdout(io.StringIO()) as output:
            rtc._log_wire_image_encoding("jpeg224", 92)
        self.assertIn(f"backend={backend}", output.getvalue())
        self.assertEqual("--with pillow" in output.getvalue(), backend == "pyav")


class DiagnosticTests(unittest.TestCase):
    def test_effective_bounds_cover_locked_tail_encoder_offsets(self):
        low, high = rtc.default_piper_bounds()
        anchor = np.zeros(rtc.ACTION_DIM)
        anchor[4] = high[4] + 2e-4
        tail = np.zeros_like(anchor)
        tail[8] = low[8] - 2e-4
        tail[list(rtc.GRIPPER_INDICES)] = high[list(rtc.GRIPPER_INDICES)] + 2e-4

        eff_low, eff_high = rtc._effective_continuation_bounds(low, high, anchor, tail)
        self.assertAlmostEqual(eff_high[4], anchor[4] + 1e-4)
        self.assertAlmostEqual(eff_low[8], tail[8] - 1e-4)
        grip = list(rtc.GRIPPER_INDICES)
        np.testing.assert_array_equal(eff_low[grip], low[grip])
        np.testing.assert_array_equal(eff_high[grip], high[grip])

    def test_worst_arm_joint_excludes_grippers(self):
        state = np.zeros(rtc.ACTION_DIM, dtype=np.float32)
        cmd = state.copy()
        cmd[8] = np.deg2rad(-8.42)
        cmd[6] = 10
        degrees, joint = rtc._max_arm_delta(cmd, state)
        self.assertAlmostEqual(degrees, 8.42, places=3)
        self.assertEqual(joint, "R_J2")

    def test_timestamp_age_skew_and_fallback(self):
        now = 1_800_000_000_000_000
        cameras = dict(zip(rtc.CAMERA_ORDER, (now - 24_100, now - 18_000, now - 14_000)))
        robots = {"left": SimpleNamespace(obs_ts_us=now - 12_800), "right": SimpleNamespace(obs_ts_us=now - 17_000)}
        self.assertEqual(rtc._observation_timing(cameras, robots, now), (24.1, 11.3))
        monotonic = {name: ts - now + 80_000 for name, ts in cameras.items()}
        monotonic_robots = {"left": SimpleNamespace(obs_ts_us=np.int64(67_200))}
        self.assertEqual(rtc._observation_timing(monotonic, monotonic_robots, now), (None, 11.3))
        self.assertEqual(rtc._observation_timing(cameras, monotonic_robots, now), (24.1, None))
        self.assertEqual(rtc._observation_timing(cameras, {"mock": SimpleNamespace()}, now), (24.1, None))
        self.assertEqual(rtc._observation_timing({}, robots, now), (None, None))
        for invalid in (None, -1, "123", True, np.nan, 10**16):
            self.assertIsNone(rtc._read_obs_timestamp_us(SimpleNamespace(obs_ts_us=invalid)))

        key = "third_person"
        frame = np.zeros((1, 1, 3), dtype=np.uint8)
        fallback, timestamps = {}, {}
        full = {key: SimpleNamespace(rgb_frame=frame, obs_ts_us=cameras[key])}
        undecoded = {key: SimpleNamespace(rgb_frame=None, obs_ts_us=now)}
        rtc._match_camera_rgb(full, key, fallback, timestamps)
        self.assertIs(rtc._match_camera_rgb(undecoded, key, fallback, timestamps), frame)
        self.assertEqual(timestamps[key], cameras[key])


class WebSocketTimeoutTests(unittest.IsolatedAsyncioTestCase):
    async def test_timeout_covers_send_and_receive(self):
        async def hang(*args):
            await asyncio.Future()

        for stalled in ("send", "recv"):
            with self.subTest(stalled=stalled), patch.object(rtc, "packb", return_value=b"obs"):
                client = rtc.OpenPIRTCWebSocketClient("ws://mock")
                transport = SimpleNamespace(send=AsyncMock(), recv=AsyncMock(), close=AsyncMock())
                getattr(transport, stalled).side_effect = hang
                client._ws = transport
                try:
                    with self.assertRaisesRegex(TimeoutError, r"Policy inference timed out after 0\.01s"):
                        await client.infer({}, timeout_s=0.01)
                finally:
                    await client.close()
                transport.close.assert_awaited_once()

    async def test_websocket_client_adapts_to_server_horizon_50(self):
        meta = {"action_horizon": 50, "piper_rtc": {"protocol_version": 3, "horizon": 50}}
        actions_50 = np.zeros((50, rtc.ACTION_DIM), dtype=np.float32)
        actions_30 = np.zeros((30, rtc.ACTION_DIM), dtype=np.float32)
        ws = SimpleNamespace(
            recv=AsyncMock(side_effect=[rtc.packb(meta), rtc.packb({"actions": actions_50}), rtc.packb({"actions": actions_30})]),
            send=AsyncMock(),
            close=AsyncMock(),
        )
        fake_websockets = SimpleNamespace(connect=AsyncMock(return_value=ws))
        with patch.dict(sys.modules, {"websockets": fake_websockets}):
            client = rtc.OpenPIRTCWebSocketClient("ws://mock")
            await client.connect()
            self.assertEqual(client.action_horizon, 50)
            res, _ = await client.infer({"state": np.zeros(rtc.ACTION_DIM, dtype=np.float32)})
            self.assertEqual(res["actions"].shape, (50, rtc.ACTION_DIM))
            with self.assertRaisesRegex(RuntimeError, r"expected=\(50, 14\)"):
                await client.infer({"state": np.zeros(rtc.ACTION_DIM, dtype=np.float32)})
            await client.close()


class WaterReleaseRtcTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.state = np.zeros(rtc.ACTION_DIM, dtype=np.float32)
        self.state[[1, 6, 8, 13]] = [2.1, .094, 1.9, .1]
        self.held = self.state.copy()
        self.held[6] = .096
        # Even a new prediction may try to re-grasp. Keep that proposal intact
        # for diagnosis, but never use it to build a trajectory or a prefix.
        self.prediction = np.tile(self.state, (50, 1))
        self.prediction[:, 6] = .002
        self.prediction[:, 0] = np.linspace(0, .02, 50)

    def runner(self, *flags):
        async def infer(payload):
            reply = (rtc_reply(self.prediction, payload) if "rtc" in payload
                     else {"actions": self.prediction})
            return reply, 1., 210.

        args = rtc.parse_args(["--execute", "--water-cycle", "--require-open-grippers", *flags])
        r = rtc._RtcV3Runner(
            args, horizon=50, s_min=8, d_init=9, nominal_delay_steps=9, hard_prefix_lock=False,
            infer_chunk=AsyncMock(side_effect=infer), run_log=Mock(), print_line=Mock(),
        )
        self.addAsyncCleanup(r.close)
        r.chunk_id = 12
        r.prev_cmd = self.held.copy()
        r.active_actions = self.prediction.copy()
        if r.use_c2:
            r._install_trajectory(r.active_actions, 0)
        return r

    async def test_release_restarts_at_hold_and_subsequent_guidance_cannot_close(self):
        for flags in ([], ["--rtc-adaptive"], ["--rtc-adaptive", "--rtc-align-prefix"],
                      ["--rtc-trajectory", "direct", "--rtc-adaptive"]):
            with self.subTest(flags=flags):
                r = self.runner(*flags)
                sent = self.held[list(rtc.ARM_INDICES)]
                r.confirm_cup_release(51, self.state, 500)
                for tick in range(51, 100):
                    raw, cmd, chunk, index, hold = await r.step(
                        tick, self.state, {"state": self.state}, oldest_us=500 + tick - 51, sent_arms=sent,
                    )
                    self.assertAlmostEqual(cmd[6], .096)
                    if tick <= 52:
                        self.assertEqual((chunk, index, hold), (12, 0, "water_release_hold"))
                        np.testing.assert_array_equal(cmd, self.held)
                    if tick == 53:
                        self.assertEqual((chunk, index, hold), (13, 0, None))
                        if r.use_c2:
                            np.testing.assert_array_equal(raw, self.held)
                            np.testing.assert_array_equal(r.trajectory.initial_velocity, 0)
                    if r.pending:
                        await r.pending.task
                    if chunk == 14:
                        break
                self.assertEqual(chunk, 14)
                self.assertGreater(cmd[0], 0)
                self.assertEqual(r.infer_chunk.await_count, 2)
                cold, guided = [call.args[0] for call in r.infer_chunk.await_args_list]
                self.assertNotIn("rtc", cold)
                self.assertAlmostEqual(cold["state"][6], .094)
                np.testing.assert_allclose(guided["rtc"]["previous_actions"][:, 6], .096)
                np.testing.assert_allclose(r.active_actions[:, 6], .096)
                np.testing.assert_allclose(self.prediction[:, 6], .002)
                r.confirm_cup_release(tick + 1, self.state, 1000)
                self.assertIsNone(r.replan_after_us)

    async def test_release_waits_for_old_request_tracking_and_open_feedback_with_timeout(self):
        r = self.runner("--rtc-adaptive")
        old = asyncio.get_running_loop().create_future()
        r.pending = rtc.PendingChunk(old, "rtc_v3", 46, 8, 9, self.prediction)
        r.confirm_cup_release(51, self.state, 500)
        lagged = self.state.copy()
        lagged[0] = .3
        approaching = self.state.copy()
        approaching[0] = .18  # below the hold limit but still above the resume limit
        for tick, feedback in enumerate((self.state, lagged, approaching, self.prediction[0]), 51):
            _, cmd, _, _, hold = await r.step(tick, feedback, {}, oldest_us=550)
            self.assertEqual(hold, "water_release_hold")
            np.testing.assert_array_equal(cmd, self.held)
            if tick == 51:
                self.assertFalse(old.cancelled())
                old.set_result(({"actions": self.prediction}, 1., 210.))
        self.assertIsNone(r.pending)
        r.infer_chunk.assert_not_called()
        r.replan_deadline = rtc.time.monotonic() - .1
        with self.assertRaisesRegex(TimeoutError, "water_release"):
            await r.step(55, self.state, {}, oldest_us=600)

    async def test_endpoint_recovery_keeps_the_confirmed_opening_and_validates_raw_values(self):
        r = self.runner("--rtc-adaptive")
        r.confirm_cup_release(51, self.state, 500)
        await r.step(52, self.state, {}, oldest_us=501)
        await r.pending.task
        await r.step(53, self.state, {}, oldest_us=502)
        r.cursor = r.horizon
        r.trajectory_elapsed = r.trajectory.duration
        for tick in (110, 111):
            _, cmd, _, _, hold = await r.step(tick, self.state, {}, oldest_us=600 + tick)
            self.assertEqual(hold, "endpoint_hold")
            self.assertAlmostEqual(cmd[6], .096)
        self.assertEqual(r.pending.mode, "recovery_cold_start")
        await r.pending.task
        await r.step(112, self.state, {}, oldest_us=712)
        np.testing.assert_allclose(r.active_actions[:, 6], .096)
        invalid = self.prediction.copy()
        invalid[4, 6] = np.nan
        with self.assertRaisesRegex(ValueError, "outside bounds"):
            r._clip_chunk(invalid)

    async def test_failed_inflight_exchange_is_not_reused(self):
        r = self.runner()
        old = asyncio.get_running_loop().create_future()
        old.set_exception(TimeoutError("old exchange failed"))
        r.pending = rtc.PendingChunk(old, "rtc_v3", 46, 8, 9, self.prediction)
        r.confirm_cup_release(51, self.state, 500)
        with self.assertRaisesRegex(TimeoutError, "old exchange failed"):
            await r.step(51, self.state, {}, oldest_us=500)
        r.infer_chunk.assert_not_called()


class LiveLoopTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.log_dir = Path(stack.enter_context(TemporaryDirectory())) / "logs"
        self.output = io.StringIO()
        stack.enter_context(redirect_stdout(self.output))
        self.policy = SimpleNamespace(
            metadata={
                "piper_rtc": {
                    "protocol_version": 3,
                    "prefix_conditioning": "flow-bridge-v1",
                    "hard_prefix_lock": True,
                    "supports_jpeg_images": True,
                }
            },
            infer=AsyncMock(),
        )
        self.policy_context = stack.enter_context(patch.object(rtc, "OpenPIRTCWebSocketClient")).return_value
        self.policy_context.__aenter__.return_value = self.policy
        self.rollio = SimpleNamespace(action_targets=(), close=AsyncMock(), publish_action=AsyncMock())
        self.channels = ("left_arm", "left_gripper", "right_arm", "right_gripper")
        self.rollio.action_targets = tuple(SimpleNamespace(channel=name, topic=name) for name in self.channels)
        package = SimpleNamespace(Client=SimpleNamespace(connect=AsyncMock(return_value=self.rollio)))
        stack.enter_context(patch.dict(sys.modules, {"rollio_policy_client": package}))
        self.rollio.snapshot = self._snapshots
        self.wait_at_tick = {}

    def args(self, *argv):
        return rtc.parse_args(["--log-dir", str(self.log_dir), "--rtc-trajectory", "direct", *argv])

    async def test_default_c2_uses_old_reference_for_early_and_held_handoffs(self):
        state = np.zeros(rtc.ACTION_DIM, dtype=np.float32)
        horizon = 30
        old = np.tile(state, (horizon, 1))
        old[:, 0] = np.linspace(0.0, 0.08, horizon)
        old[:, 7] = np.linspace(0.0, -0.05, horizon)
        new = old.copy()
        new[:, 0] += 0.06
        new[:, 7] -= 0.04

        for after_hold in (False, True):
            with self.subTest(after_hold=after_hold):
                ready = asyncio.Event()

                async def infer(payload):
                    if "rtc" not in payload:
                        return {"actions": old}, 0.0, 0.0
                    await ready.wait()
                    return rtc_reply(new, payload), 0.0, 0.0

                runner = rtc._RtcV3Runner(
                    rtc.parse_args([]), horizon=horizon, s_min=8, d_init=8, nominal_delay_steps=None,
                    hard_prefix_lock=False, infer_chunk=infer, run_log=Mock(), print_line=Mock(),
                )
                try:
                    for tick in range(180):
                        await runner.step(tick, state, {})
                        if runner.pending is not None and (not after_hold or runner.cursor == horizon):
                            break
                    else:
                        self.fail("RTC runner did not reach the requested switch point")
                    previous = runner.trajectory
                    elapsed = runner.trajectory_elapsed
                    dispatch = runner.pending.dispatch_s
                    used = runner.cursor - dispatch
                    target = previous.sample(elapsed)
                    velocity, acceleration = previous.derivatives(elapsed)
                    ready.set()
                    await runner.pending.task
                    raw, _, chunk, _, _ = await runner.step(tick + 1, state, {})
                    self.assertEqual((chunk, runner.trajectory_offset), (1, used))
                    np.testing.assert_allclose(raw, target, atol=1e-7)
                    np.testing.assert_allclose(runner.trajectory.initial_velocity, velocity, atol=1e-7)
                    np.testing.assert_allclose(runner.trajectory.initial_acceleration, acceleration, atol=1e-7)
                    self.assertEqual(runner.trajectory.locked_steps, 0 if after_hold else 7)
                    if not after_hold:
                        np.testing.assert_allclose(runner.active_actions[used:8], old[dispatch + used:dispatch + 8])
                finally:
                    await runner.close()

    def test_faster_overlap_shortens_only_inherited_free_intervals(self):
        horizon = 30
        state = np.zeros(rtc.ACTION_DIM, dtype=np.float32)
        actions = np.tile(state, (horizon, 1))
        actions[:, 0] = np.arange(horizon) * 0.001
        previous = rtc.Continuation(state, state, actions, intervals=np.full(horizon, 0.1))
        next_actions = np.vstack([actions[1:], actions[-1]])
        plans = []
        for args in ([], ["--rtc-faster-overlap"]):
            runner = rtc._RtcV3Runner(
                rtc.parse_args(args), horizon=horizon, s_min=8, d_init=8, nominal_delay_steps=None,
                hard_prefix_lock=False, infer_chunk=AsyncMock(), run_log=Mock(), print_line=Mock(),
            )
            runner.trajectory = previous
            runner.trajectory_elapsed = 0.25
            runner._install_trajectory(next_actions, 1, locked_steps=2, old_request_index=1)
            plans.append(runner.trajectory)

        baseline, faster = plans
        np.testing.assert_allclose(faster.requested_intervals[:2], baseline.requested_intervals[:2])
        np.testing.assert_allclose(faster.requested_intervals[2:-1], baseline.requested_intervals[2:-1] * 0.9)
        self.assertAlmostEqual(faster.requested_intervals[-1], baseline.requested_intervals[-1])
        self.assertLess(faster.duration, baseline.duration)
        for t in (0, faster.locked_duration):
            np.testing.assert_allclose(faster.sample(t), baseline.sample(t), atol=1e-8)
            np.testing.assert_allclose(faster.derivatives(t), baseline.derivatives(t), atol=1e-8)

    def test_smooth_waypoints_damps_small_reversals_and_retimes_free_suffix(self):
        horizon = 30
        state = np.zeros(rtc.ACTION_DIM, dtype=np.float32)
        actions = np.tile(state, (horizon, 1))
        actions[1::2, 0] = np.deg2rad(0.4)
        actions[5, 7] = np.deg2rad(2)
        actions[:, 6] = 0.001
        results = []
        for args in ([], ["--rtc-smooth-waypoints"]):
            targets = actions.copy()
            runner = rtc._RtcV3Runner(
                rtc.parse_args(args), horizon=horizon, s_min=8, d_init=8, nominal_delay_steps=None,
                hard_prefix_lock=False, infer_chunk=AsyncMock(), run_log=Mock(), print_line=Mock(),
            )
            runner.prev_cmd = state
            runner._install_trajectory(targets, 0)
            results.append((targets, runner.trajectory))

        (_, baseline), (filtered, smoothed) = results
        np.testing.assert_allclose(filtered[1:-1, 0], np.deg2rad(0.2))
        np.testing.assert_array_equal(filtered[[0, -1]], actions[[0, -1]])
        np.testing.assert_array_equal(filtered[:, [6, 7, 13]], actions[:, [6, 7, 13]])
        self.assertLess(smoothed.duration, baseline.duration)
        np.testing.assert_allclose(smoothed.initial_velocity, baseline.initial_velocity)
        np.testing.assert_allclose(smoothed.initial_acceleration, baseline.initial_acceleration)

    def read_logs(self, mode):
        text_path, = self.log_dir.glob("*.log")
        events_path, = self.log_dir.glob("*.jsonl")
        self.assertEqual(text_path.stem, events_path.stem)
        self.assertRegex(text_path.stem, rf"^run_\d{{8}}_\d{{6}}_{mode}$")
        self.assertIn(str(text_path), self.output.getvalue())
        self.assertIn(str(events_path), self.output.getvalue())

        def reject_nonfinite(value):
            self.fail(f"Invalid JSON constant: {value}")

        events = [json.loads(line, parse_constant=reject_nonfinite) for line in events_path.read_text().splitlines()]
        self.assertTrue(all(isinstance(event["ts"], float) for event in events))
        text = text_path.read_text()
        self.assertEqual(text, self.output.getvalue())
        return text, events

    async def _snapshots(self, **kwargs):
        for tick in range(40):
            if tick in self.wait_at_tick:
                await asyncio.wait_for(self.wait_at_tick[tick].wait(), 2.0)
            robots = {}
            for side in ("left", "right"):
                robots[f"{side}/joint_position"] = SimpleNamespace(values=[tick / 100] * 6)
                robots[f"{side}/parallel_position"] = SimpleNamespace(values=[0.0])
            images = {name: SimpleNamespace(rgb_frame=np.zeros((8, 16, 3), dtype=np.uint8)) for name in rtc.CAMERA_ORDER}
            yield SimpleNamespace(robots=robots, images=images, recv_ts_us=tick)

    @staticmethod
    def _gentle_trajectory(horizon: int = rtc.HORIZON, amp: float = 0.06, start: float = 0.0) -> np.ndarray:
        """Return a valid, smooth [horizon, 14] trajectory well inside 1.35 rad/s and 4.5 rad/s^2 from rest."""
        t = (np.arange(horizon, dtype=np.float64) + 1.0) / horizon
        pos = start + amp * (0.5 * (1.0 - np.cos(np.pi * t)))
        out = np.zeros((horizon, rtc.ACTION_DIM), dtype=np.float32)
        for idx_pos, dim_idx in enumerate(rtc.ARM_INDICES):
            # Keep J3 ([-2.967, 0.0]) non-positive so actions match hardware joint bounds without clipping.
            out[:, dim_idx] = -pos if (idx_pos % 6) == 2 else pos
        return out

    async def test_wrong_experiment_blocks_execution_before_warmup_and_rollio(self):
        args = self.args("--execute", "--expected-exp-name", "new")
        self.policy.metadata["exp_name"] = "old"
        with self.assertRaisesRegex(RuntimeError, "exp_name"):
            await rtc.run_live_client(args)
        self.policy.infer.assert_not_awaited()
        sys.modules["rollio_policy_client"].Client.connect.assert_not_awaited()
        self.rollio.publish_action.assert_not_awaited()

    async def test_adaptive_dry_run_validates_frames_and_never_publishes(self):
        async def stamped(**kwargs):
            async for snapshot in self._snapshots(**kwargs):
                for item in (*snapshot.images.values(), *snapshot.robots.values()):
                    item.obs_ts_us = rtc.time.time_ns() // 1000 - 80_000
                yield snapshot

        self.rollio.snapshot = stamped
        self.policy.infer.return_value = ({"actions": self._gentle_trajectory()}, 220.0)
        args = self.args("--rtc-trajectory", "c2", "--rtc-adaptive", "--skip-rtc-warmup",
                         "--dry-run", "--max-ticks", "4", "--image-encoding", "raw", "--rtc-retime-relaxation", "0.7")
        self.assertEqual(await rtc.run_live_client(args), 0)
        self.policy.infer.assert_awaited_once()
        self.rollio.publish_action.assert_not_awaited()

    async def _gripper_snapshots(self, left, right):
        async for snap in self._snapshots():
            for side, width in (("left", left), ("right", right)):
                snap.robots[f"{side}/joint_position"].values = [0.0] * 6
                snap.robots[f"{side}/parallel_position"].values = [width(snap.recv_ts_us)]
            for item in (*snap.images.values(), *snap.robots.values()):
                item.obs_ts_us = rtc.time.time_ns() // 1000 - 80_000
            yield snap

    async def test_c2_dry_run_bounds_only_reference_for_102_5_mm_feedback(self):
        self.rollio.snapshot = lambda **kw: self._gripper_snapshots(lambda t: .1025, lambda t: .0745)
        self.policy.infer.return_value = ({"actions": self._gentle_trajectory()}, 220.0)
        args = self.args("--rtc-trajectory", "c2", "--rtc-adaptive", "--skip-rtc-warmup",
                         "--dry-run", "--max-ticks", "2", "--image-encoding", "raw")
        self.assertEqual(await rtc.run_live_client(args), 0)
        self.rollio.publish_action.assert_not_awaited()
        self.assertAlmostEqual(self.policy.infer.await_args.args[0]["state"][6], .1025)
        _, events = self.read_logs("dryrun_rtc")
        self.assertEqual(sum(e["event"] == "gripper_anchor_clipped" for e in events), 1)
        first = next(e for e in events if e["event"] == "tick")
        self.assertAlmostEqual(first["state"][6], .1025)
        self.assertAlmostEqual(first["cmd"][6], .100)
        self.assertAlmostEqual(first["cmd"][13], .0745)

    async def test_c2_bounds_right_reference_after_startup_opening(self):
        self.rollio.snapshot = lambda **kw: self._gripper_snapshots(lambda t: .095, lambda t: .1025 if t else .001)
        self.policy.infer.return_value = ({"actions": self._gentle_trajectory()}, 220.0)
        args = self.args("--rtc-trajectory", "c2", "--rtc-adaptive", "--skip-rtc-warmup",
                         "--execute", "--require-open-grippers", "--max-ticks", "1", "--image-encoding", "raw")
        self.assertEqual(await rtc.run_live_client(args), 0)
        commands = self.rollio.publish_action.await_args_list
        self.assertEqual(len(commands), 16)
        self.assertAlmostEqual(commands[-1].kwargs["values"][0], .100)
        self.assertAlmostEqual(commands[-3].kwargs["values"][0], .095)
        self.assertAlmostEqual(self.policy.infer.await_args.args[0]["state"][13], .1025)

    async def test_continuous_cancellation_closes_clients_without_extra_commands(self):
        async def interrupted(**kwargs):
            async for snapshot in self._gripper_snapshots(lambda t: .095, lambda t: .095):
                yield snapshot
                raise asyncio.CancelledError

        self.rollio.snapshot = interrupted
        self.policy.infer.return_value = ({"actions": self._gentle_trajectory()}, 220.0)
        args = self.args("--rtc-trajectory", "c2", "--rtc-adaptive", "--skip-rtc-warmup",
                         "--execute", "--require-open-grippers", "--image-encoding", "raw")
        self.assertIsNone(args.max_ticks)
        with self.assertRaises(asyncio.CancelledError):
            await rtc.run_live_client(args)
        self.rollio.close.assert_awaited_once()
        self.policy_context.__aexit__.assert_awaited_once()
        self.assertEqual(self.rollio.publish_action.await_count, len(self.channels))
        _, events = self.read_logs("execute_rtc")
        self.assertEqual(events[-1]["event"], "stop")
        self.assertEqual(events[-1]["error"], "CancelledError")

    async def test_c2_rejects_large_feedback_error_before_opening(self):
        self.rollio.snapshot = lambda **kw: self._gripper_snapshots(lambda t: .120, lambda t: .001)
        args = self.args("--rtc-trajectory", "c2", "--rtc-adaptive", "--skip-rtc-warmup",
                         "--execute", "--require-open-grippers", "--max-ticks", "1", "--image-encoding", "raw")
        with self.assertRaisesRegex(ValueError, "Invalid startup gripper feedback"):
            await rtc.run_live_client(args)
        self.rollio.publish_action.assert_not_awaited()
        self.policy.infer.assert_not_awaited()

    async def test_adaptive_missing_timestamp_stops_before_startup_open(self):
        args = self.args("--rtc-trajectory", "c2", "--rtc-adaptive", "--skip-rtc-warmup",
                         "--execute", "--require-open-grippers", "--image-encoding", "raw")
        with self.assertRaisesRegex(RuntimeError, "timestamps"):
            await rtc.run_live_client(args)
        self.rollio.publish_action.assert_not_awaited()

    async def test_aligned_stale_device_targets_block_even_startup_opening(self):
        self.rollio.snapshot = lambda **kw: self._gripper_snapshots(lambda t: .001, lambda t: .001)
        args = self.args("--rtc-adaptive", "--rtc-align-prefix", "--skip-rtc-warmup",
                         "--execute", "--require-open-grippers", "--image-encoding", "raw")
        with patch.object(rtc, "SentArmTargets") as tap:
            tap.return_value.read.side_effect = RuntimeError("Stale PiPER target")
            with self.assertRaisesRegex(RuntimeError, "Stale PiPER target"):
                await rtc.run_live_client(args)
        self.rollio.publish_action.assert_not_awaited()
        self.policy.infer.assert_not_awaited()
        self.rollio.close.assert_awaited_once()

    async def test_aligned_live_records_driver_targets_separately_from_feedback(self):
        self.rollio.snapshot = lambda **kw: self._gripper_snapshots(lambda t: .095, lambda t: .095)
        self.policy.infer.return_value = ({"actions": self._gentle_trajectory()}, 220.0)
        args = self.args("--rtc-adaptive", "--rtc-align-prefix", "--skip-rtc-warmup", "--max-ticks", "2",
                         "--execute", "--require-open-grippers", "--image-encoding", "raw")
        sent = np.zeros(12, dtype=np.float32)
        sent[0], sent[6] = .01, -.01
        with patch.object(rtc, "SentArmTargets") as tap:
            tap.return_value.read.return_value = sent, [101, 102]
            self.assertEqual(await rtc.run_live_client(args), 0)
            self.assertEqual(tap.return_value.read.call_count, 2)
        self.assertEqual(self.rollio.publish_action.await_count, 2 * len(self.channels))
        _, events = self.read_logs("execute_rtc")
        ticks = [e for e in events if e["event"] == "tick"]
        self.assertEqual(len(ticks), 2)
        for tick in ticks:
            np.testing.assert_array_equal(tick["sent_arms"], sent)
            self.assertEqual(tick["sent_arm_ts_us"], [101, 102])
            self.assertEqual(tick["state"][0], 0.0)

    async def test_rtc_warmup_calibrates_delay_and_tracks_max_latency_budget_without_truncation(self):
        actions0 = self._gentle_trajectory(amp=0.12)
        requests = []
        dispatched_ticks = {}

        async def snapshots(**kwargs):
            for tick in range(55):
                if tick in self.wait_at_tick:
                    await asyncio.wait_for(self.wait_at_tick[tick].wait(), 2.0)
                robots = {
                    f"{side}/joint_position": SimpleNamespace(values=[0.0] * 6) for side in ("left", "right")
                }
                for side in ("left", "right"):
                    robots[f"{side}/parallel_position"] = SimpleNamespace(values=[0.0])
                images = {name: SimpleNamespace(rgb_frame=np.zeros((8, 16, 3), dtype=np.uint8)) for name in rtc.CAMERA_ORDER}
                yield SimpleNamespace(robots=robots, images=images, recv_ts_us=tick)

        done_events = {1: asyncio.Event(), 2: asyncio.Event()}
        self.wait_at_tick = {}

        async def infer(payload, *, timeout_s):
            idx = len(requests)
            requests.append(payload)
            if idx < 4:
                # Warmup: 1 cold probe + 1 compile probe + 2 timed probes (max 250ms + 20ms prep -> nominal 9 -> d_init 9).
                rtts = (150.0, 180.0, 200.0, 250.0)[idx]
                if "rtc" in payload:
                    prev = payload["rtc"]["previous_actions"]
                    d = payload["rtc"]["inference_delay"]
                    out = np.vstack([prev[:d], np.repeat(prev[d - 1 : d], rtc.HORIZON - d, axis=0)]).astype(np.float32)
                    return rtc_reply(out, payload, hard=True), rtts
                return {"actions": actions0.copy()}, rtts
            if idx == 4:
                # Tick 0 cold_start -> unstretched gentle trajectory (s_min=8, d_init=9 -> dispatch chunk 1 at tick 8).
                return {"actions": actions0.copy()}, 20.0
            # Live RTC chunks: chunk 1 arrives before the prediction, chunk 2 spikes to 12 ticks (used=12 > d=9).
            prev = payload["rtc"]["previous_actions"]
            d = payload["rtc"]["inference_delay"]
            out = np.vstack([prev[:d], np.repeat(prev[d - 1 : d], rtc.HORIZON - d, axis=0)]).astype(np.float32)
            chunk_num = idx - 4
            dispatched_ticks[chunk_num] = payload["rtc"]
            if chunk_num == 1:
                await asyncio.sleep(0)
                done_events[1].set()
            elif chunk_num == 2:
                await done_events[2].wait()
            else:
                await asyncio.sleep(0)
            return {
                "actions": out,
                "rtc_status": {
                    "roundtrip_passed": True,
                    "hard_prefix_lock": True,
                    "prefix_conditioning": "flow-bridge-v1",
                    "inference_delay": d,
                    "execution_horizon": payload["rtc"]["execution_horizon"],
                    "prefix_length": len(prev),
                    "locked_steps": d,
                },
            }, 40.0

        async def timed_snapshots(**kwargs):
            async for snap in snapshots(**kwargs):
                t = snap.recv_ts_us
                await asyncio.sleep(0)
                if t == 28:
                    done_events[2].set()
                    await asyncio.sleep(0)
                    await asyncio.sleep(0)
                yield snap

        self.rollio.snapshot = timed_snapshots
        self.policy.infer.side_effect = infer
        args = self.args("--max-ticks", "42", "--image-encoding", "raw")
        with patch.object(rtc.time, "perf_counter", side_effect=[k * 0.001 for k in range(60)]):
            self.assertEqual(await rtc.run_live_client(args), 0)

        # Warmup ran 4 synthetic calls before tick 0 cold_start, calibrating d_init=9.
        self.assertEqual(dispatched_ticks[1]["inference_delay"], 9)
        self.assertEqual(dispatched_ticks[1]["execution_horizon"], 8)
        self.assertEqual(dispatched_ticks[2]["inference_delay"], 9)
        # Spike arrival (used=12 > 9) immediately bumps LatencyBudget.estimate to 12 for chunk 3 without overlap-4 truncation.
        self.assertEqual(dispatched_ticks[3]["inference_delay"], 12)
        self.assertEqual(dispatched_ticks[3]["execution_horizon"], 12)

    async def test_rtc_dispatch_clamps_wire_delay_without_clamping_budget(self):
        infer = AsyncMock()
        runner = rtc._RtcV3Runner(
            self.args(), horizon=30, s_min=10, d_init=9, nominal_delay_steps=9,
            hard_prefix_lock=True, infer_chunk=infer, run_log=Mock(), print_line=Mock(),
        )
        self.addAsyncCleanup(runner.close)
        runner.active_actions = np.zeros((30, rtc.ACTION_DIM), dtype=np.float32)
        runner.budget.observe(16)
        runner.cursor = 9
        runner._maybe_dispatch_next(9, {}, endpoint_hold=False)
        self.assertIsNone(runner.pending)

        runner.cursor = 15
        runner._maybe_dispatch_next(15, {}, endpoint_hold=False)
        self.assertEqual(runner.pending.delay, 15)
        await runner.pending.task
        request = infer.call_args.args[0]["rtc"]
        self.assertEqual((request["execution_horizon"], request["inference_delay"]), (15, 15))
        self.assertEqual(runner.budget.estimate, 16)

    async def test_rtc_atomically_swaps_at_consumed_row_for_early_on_time_and_late_replies(self):
        horizon, s, delay = 30, 8, 8
        old = np.zeros((horizon, rtc.ACTION_DIM), dtype=np.float32)
        old[:, 0] = np.arange(horizon) * 0.002
        new = old.copy()
        new[:, 0] += 0.08
        new[:, 6] = 0.10

        for used, paused_ticks in ((3, 0), (delay, 0), (12, 0), (3, 4)):
            with self.subTest(used=used, paused_ticks=paused_ticks):
                ready = asyncio.Event()

                async def infer(payload):
                    if "rtc" not in payload:
                        return {"actions": old}, 0.0, 0.0
                    np.testing.assert_array_equal(payload["rtc"]["previous_actions"], old[s:])
                    self.assertEqual(payload["rtc"]["inference_delay"], delay)
                    self.assertEqual(payload["rtc"]["execution_horizon"], s)
                    await ready.wait()
                    return rtc_reply(new, payload), 0.0, 0.0

                runner = rtc._RtcV3Runner(
                    self.args("--execute"), horizon=horizon, s_min=s, d_init=delay, nominal_delay_steps=None,
                    hard_prefix_lock=False, infer_chunk=infer, run_log=Mock(), print_line=Mock(),
                )
                try:
                    state = np.zeros(rtc.ACTION_DIM, dtype=np.float32)
                    for tick in range(s + used):
                        raw, _, chunk_id, index, hold = await runner.step(tick, state, {})
                        np.testing.assert_array_equal(raw, old[tick])
                        self.assertEqual((chunk_id, index, runner.cursor, hold), (0, tick, tick + 1, None))
                    lagged_state = state.copy()
                    lagged_state[0] = -0.30
                    for tick in range(s + used, s + used + paused_ticks):
                        _, _, _, index, hold = await runner.step(tick, lagged_state, {})
                        self.assertEqual((index, runner.cursor, hold), (s + used, s + used, "lag_hold"))
                    ready.set()
                    await runner.pending.task
                    raw, _, chunk_id, index, hold = await runner.step(s + used + paused_ticks, state, {})
                    np.testing.assert_array_equal(runner.active_actions, new)
                    np.testing.assert_array_equal(raw, new[used])
                    self.assertEqual((chunk_id, index, runner.cursor, hold), (1, used, used + 1, None))
                    self.assertEqual(runner.budget.estimate, max(delay, used))
                finally:
                    await runner.close()

    async def test_rtc_over_window_spike_recovers_and_resumes_guided_chunks(self):
        horizon = 30
        actions = np.zeros((horizon, rtc.ACTION_DIM), dtype=np.float32)
        spike_ready = asyncio.Event()
        guided_requests = []

        async def snapshots(**kwargs):
            first = await anext(self._snapshots())
            for tick in range(80):
                if tick == 32:
                    # Reply after the 20-step overlap has been fully consumed.
                    spike_ready.set()
                await asyncio.sleep(0)
                yield SimpleNamespace(robots=first.robots, images=first.images, recv_ts_us=tick)

        async def infer(payload, *, timeout_s):
            request = payload.get("rtc")
            if request is None:
                return {"actions": actions.copy()}, 460.0
            guided_requests.append(request)
            is_spike = len(guided_requests) == 1
            if is_spike:
                await spike_ready.wait()
            return rtc_reply(actions.copy(), payload), 864.0 if is_spike else 460.0

        self.rollio.snapshot = snapshots
        self.policy.infer.side_effect = infer
        args = self.args(
            "--skip-rtc-warmup", "--action-horizon", str(horizon), "--execute-steps", "10",
            "--initial-delay", "9", "--max-ticks", "78", "--image-encoding", "raw",
        )
        self.assertEqual(await rtc.run_live_client(args), 0)
        text, events = self.read_logs("dryrun_rtc")
        chunks = [event for event in events if event["event"] == "chunk"]
        self.assertEqual([chunk["mode"] for chunk in chunks[:4]], [
            "cold_start", "recovery_cold_start", "rtc_v3", "rtc_v3",
        ])
        rejected = next(event for event in events if event["event"] == "rtc_rejected")
        self.assertEqual((rejected["used"], rejected["d_hat"]), (20, 20))
        self.assertEqual([chunk["mode"] for chunk in chunks].count("recovery_cold_start"), 1)
        self.assertEqual(chunks[1]["d_hat"], 15)
        self.assertIn("Reset over-window LatencyBudget (20 -> 15)", text)
        self.assertEqual(guided_requests[1]["inference_delay"], 15)
        self.assertTrue(all(request["inference_delay"] <= 15 for request in guided_requests))

    async def test_rtc_early_hard_lock_handoff_preserves_prefix_without_blending(self):
        actions0 = self._gentle_trajectory(amp=0.10)
        new_chunk = actions0[10:].copy()
        new_chunk = np.vstack([new_chunk, np.repeat(new_chunk[-1:], 10, axis=0)])
        # Deviate smoothly (~5 deg) after locked prefix d=8; verify NO cosine distortion of new_chunk[:8] and bounded derivs.
        ramp = np.linspace(0.0, np.deg2rad(5.0), rtc.HORIZON - 8, dtype=np.float32)
        new_chunk[8:, rtc.ARM_INDICES] += ramp[:, None]
        # Give the new chunk a distinct gripper sequence after the locked prefix.
        new_chunk[8:, rtc.GRIPPER_INDICES] = np.linspace(0.0, 0.05, rtc.HORIZON - 8, dtype=np.float32)[:, None]

        s_min, d_init = 10, 8
        harvest_tick = s_min + 4  # Early arrival at used=4 < d=8 -> locked_remaining = 4!
        ready_chunk1 = asyncio.Event()
        self.wait_at_tick = {s_min + 1: asyncio.Event()}
        requests = []

        async def snapshots(**kwargs):
            for tick in range(30):
                await asyncio.sleep(0)
                if tick == s_min + 1:
                    await self.wait_at_tick[s_min + 1].wait()
                if tick == harvest_tick:
                    ready_chunk1.set()
                    await asyncio.sleep(0)
                    await asyncio.sleep(0)
                robots = {f"{side}/joint_position": SimpleNamespace(values=[0.0] * 6) for side in ("left", "right")}
                for side in ("left", "right"):
                    robots[f"{side}/parallel_position"] = SimpleNamespace(values=[0.0])
                images = {name: SimpleNamespace(rgb_frame=np.zeros((8, 16, 3), dtype=np.uint8)) for name in rtc.CAMERA_ORDER}
                yield SimpleNamespace(robots=robots, images=images, recv_ts_us=tick)

        async def infer(payload, *, timeout_s):
            requests.append(payload)
            if len(requests) == 1:
                return {"actions": actions0.copy()}, 20.0
            if len(requests) == 2:
                self.wait_at_tick[s_min + 1].set()
                await ready_chunk1.wait()
                return rtc_reply(new_chunk.copy(), payload, hard=True), 20.0
            prev = payload["rtc"]["previous_actions"]
            d = payload["rtc"]["inference_delay"]
            out2 = np.vstack([prev[:d], np.repeat(prev[d - 1 : d], rtc.HORIZON - d, axis=0)]).astype(np.float32)
            return rtc_reply(out2, payload, hard=True), 20.0

        self.rollio.snapshot = snapshots
        self.policy.infer.side_effect = infer
        args = self.args(
            "--skip-rtc-warmup",
            "--execute-steps",
            str(s_min),
            "--initial-delay",
            str(d_init),
            "--max-ticks",
            "28",
            "--image-encoding",
            "raw",
        )
        self.assertEqual(await rtc.run_live_client(args), 0)

        _, events = self.read_logs("dryrun_rtc")
        ticks = [e for e in events if e["event"] == "tick"]
        chunk1 = next(e for e in events if e["event"] == "chunk" and e["chunk_id"] == 1)
        self.assertEqual((chunk1["tick"], chunk1["actual_r"], chunk1["d"]), (harvest_tick, 4, 8))
        # Locked ticks 14..17 must stay identical to actions0[14..17] (no cosine blend tampering).
        for t in range(14, 18):
            np.testing.assert_allclose(ticks[t]["cmd"][:6], actions0[t, :6], atol=1e-5)
        # Next dispatch occurred only after locked prefix finished (at tick 18, chunk_cursor == 8? Trigger s_min=10 -> tick 20!).
        self.assertEqual(requests[2]["rtc"]["execution_horizon"], 10)
        # No velocity cliff across transition ticks 16..22.
        arm_steps = np.abs(np.diff([t["cmd"][0] for t in ticks]))
        self.assertLess(np.max(arm_steps) * 30.0, 1.35 + 1e-3)

    async def test_rtc_rejects_incompatible_ten_deg_jump_holds_and_recovers_cold_start(self):
        actions0 = self._gentle_trajectory(amp=0.05)
        bad_new = np.vstack([actions0[10:].copy(), np.repeat(actions0[-1:], 10, axis=0)])
        bad_new[3:, 0] += np.deg2rad(16.0)  # Violation at the actual handoff row.
        recovery_actions = np.repeat(actions0[-1:], rtc.HORIZON, axis=0)

        s_min, d_init = 10, 6
        reject_ready = asyncio.Event()
        self.wait_at_tick = {s_min + 1: asyncio.Event()}
        calls = []

        async def snapshots(**kwargs):
            for tick in range(38):
                await asyncio.sleep(0)
                if tick == s_min + 1:
                    await self.wait_at_tick[s_min + 1].wait()
                if tick == s_min + 3:
                    reject_ready.set()
                    await asyncio.sleep(0)
                    await asyncio.sleep(0)
                robots = {f"{side}/joint_position": SimpleNamespace(values=[0.0] * 6) for side in ("left", "right")}
                for side in ("left", "right"):
                    robots[f"{side}/parallel_position"] = SimpleNamespace(values=[0.0])
                images = {name: SimpleNamespace(rgb_frame=np.zeros((8, 16, 3), dtype=np.uint8)) for name in rtc.CAMERA_ORDER}
                yield SimpleNamespace(robots=robots, images=images, recv_ts_us=tick)

        async def infer(payload, *, timeout_s):
            calls.append(payload)
            if len(calls) == 1:
                return {"actions": actions0.copy()}, 20.0
            if len(calls) == 2:
                self.wait_at_tick[s_min + 1].set()
                await reject_ready.wait()
                return rtc_reply(bad_new, payload), 20.0
            return {"actions": recovery_actions.copy()}, 20.0

        self.rollio.snapshot = snapshots
        self.policy.infer.side_effect = infer
        args = self.args(
            "--skip-rtc-warmup",
            "--execute-steps",
            str(s_min),
            "--initial-delay",
            str(d_init),
            "--max-ticks",
            "35",
            "--image-encoding",
            "raw",
        )
        self.assertEqual(await rtc.run_live_client(args), 0)

        _, events = self.read_logs("dryrun_rtc")
        event_names = [e["event"] for e in events]
        self.assertIn("rtc_rejected", event_names)
        self.assertIn("endpoint_hold", event_names)
        rejected = next(e for e in events if e["event"] == "rtc_rejected")
        self.assertIn("error=16.00deg", rejected["reason"])
        old_tail = [e for e in events if e["event"] == "tick" and rejected["tick"] <= e["tick"] < rtc.HORIZON]
        self.assertEqual([e["read_idx"] for e in old_tail], list(range(rejected["tick"], rtc.HORIZON)))
        self.assertTrue(all(e["chunk_id"] == 0 for e in old_tail))
        chunks = [e for e in events if e["event"] == "chunk"]
        self.assertEqual([c["mode"] for c in chunks], ["cold_start", "recovery_cold_start"])
        self.assertNotIn("rtc", calls[2])

    async def test_rtc_aborts_cleanly_after_max_recovery_attempts(self):
        actions0 = self._gentle_trajectory(amp=0.04)
        bad_new = np.vstack([actions0[10:].copy(), np.repeat(actions0[-1:], 10, axis=0)])
        bad_new[:, 0] += np.deg2rad(15.0)

        async def long_snapshots(**kwargs):
            for tick in range(95):
                await asyncio.sleep(0)
                robots = {f"{side}/joint_position": SimpleNamespace(values=[0.0] * 6) for side in ("left", "right")}
                for side in ("left", "right"):
                    robots[f"{side}/parallel_position"] = SimpleNamespace(values=[0.0])
                images = {name: SimpleNamespace(rgb_frame=np.zeros((8, 16, 3), dtype=np.uint8)) for name in rtc.CAMERA_ORDER}
                yield SimpleNamespace(robots=robots, images=images, recv_ts_us=tick)

        async def infer(payload, *, timeout_s):
            if "rtc" in payload:
                return rtc_reply(bad_new, payload), 10.0
            return {"actions": actions0.copy()}, 10.0

        self.rollio.snapshot = long_snapshots
        self.policy.infer.side_effect = infer
        args = self.args(
            "--skip-rtc-warmup",
            "--execute-steps",
            "10",
            "--initial-delay",
            "6",
            "--max-recovery-attempts",
            "1",
            "--image-encoding",
            "raw",
        )
        with self.assertRaisesRegex(RuntimeError, "cold-start recoveries"):
            await rtc.run_live_client(args)

    async def test_rtc_expired_reply_at_hold_rejects_overlap_exhausted_and_recovers(self):
        actions0 = self._gentle_trajectory(amp=0.04)
        hold_ready = asyncio.Event()
        self.wait_at_tick = {35: asyncio.Event()}
        calls = []

        async def snapshots(**kwargs):
            for tick in range(42):
                await asyncio.sleep(0)
                if tick == 32:
                    hold_ready.set()
                    await asyncio.sleep(0)
                    await asyncio.sleep(0)
                robots = {f"{side}/joint_position": SimpleNamespace(values=[0.0] * 6) for side in ("left", "right")}
                for side in ("left", "right"):
                    robots[f"{side}/parallel_position"] = SimpleNamespace(values=[0.0])
                images = {name: SimpleNamespace(rgb_frame=np.zeros((8, 16, 3), dtype=np.uint8)) for name in rtc.CAMERA_ORDER}
                yield SimpleNamespace(robots=robots, images=images, recv_ts_us=tick)

        async def infer(payload, *, timeout_s):
            calls.append(payload)
            if "rtc" in payload:
                await hold_ready.wait()
                prev = payload["rtc"]["previous_actions"]
                d = payload["rtc"]["inference_delay"]
                out = np.vstack([prev[:d], np.repeat(prev[d - 1 : d], rtc.HORIZON - d, axis=0)]).astype(np.float32)
                return rtc_reply(out, payload, hard=True), 20.0
            return {"actions": actions0.copy()}, 20.0

        self.rollio.snapshot = snapshots
        self.policy.infer.side_effect = infer
        args = self.args(
            "--skip-rtc-warmup",
            "--execute-steps",
            "10",
            "--initial-delay",
            "6",
            "--max-ticks",
            "38",
            "--image-encoding",
            "raw",
        )
        self.assertEqual(await rtc.run_live_client(args), 0)
        _, events = self.read_logs("dryrun_rtc")
        rejected = [e for e in events if e["event"] == "rtc_rejected"]
        self.assertEqual(len(rejected), 1)
        self.assertIn("overlap_exhausted", rejected[0]["reason"])
        chunks = [e for e in events if e["event"] == "chunk"]
        self.assertEqual([c["mode"] for c in chunks], ["cold_start", "recovery_cold_start"])

    async def test_rtc_execute_lag_hold_pauses_action_clock_until_hardware_catches_up(self):
        # Smooth ramp reaches ~0.35 rad across 30 steps while grip stays fixed.
        t = (np.arange(rtc.HORIZON, dtype=np.float64) + 1.0) / rtc.HORIZON
        actions0 = np.zeros((rtc.HORIZON, rtc.ACTION_DIM), dtype=np.float32)
        actions0[:, 0] = 0.35 * (0.5 * (1.0 - np.cos(np.pi * t)))
        actions0[:, list(rtc.GRIPPER_INDICES)] = 0.10
        frozen_joint = 0.0

        async def snapshots(**kwargs):
            for tick in range(30):
                # Track cmd closely except hold follower frozen during ticks 10..20 so lag exceeds 0.12 rad!
                if tick >= 10 and self.rollio.publish_action.await_args_list:
                    last_cmd = self.rollio.publish_action.await_args_list[-4].kwargs["values"][0]
                    val = frozen_joint if 10 <= tick <= 20 else last_cmd
                else:
                    val = 0.0
                robots = {
                    "left/joint_position": SimpleNamespace(values=[val, 0.0, 0.0, 0.0, 0.0, 0.0]),
                    "left/parallel_position": SimpleNamespace(values=[0.10]),
                    "right/joint_position": SimpleNamespace(values=[0.0] * 6),
                    "right/parallel_position": SimpleNamespace(values=[0.10]),
                }
                images = {name: SimpleNamespace(rgb_frame=np.zeros((8, 16, 3), dtype=np.uint8)) for name in rtc.CAMERA_ORDER}
                yield SimpleNamespace(robots=robots, images=images, recv_ts_us=tick)

        self.rollio.snapshot = snapshots
        self.policy.infer.return_value = ({"actions": actions0}, 10.0)
        args = self.args(
            "--execute",
            "--no-open-grippers-on-start",
            "--skip-rtc-warmup",
            "--tracking-lag-hold-rad",
            "0.12",
            "--execute-steps",
            "25",
            "--initial-delay",
            "4",
            "--max-ticks",
            "28",
            "--image-encoding",
            "raw",
        )
        self.assertEqual(await rtc.run_live_client(args), 0)
        _, events = self.read_logs("execute_rtc")
        lag_holds = [e for e in events if e["event"] == "lag_hold"]
        self.assertGreater(len(lag_holds), 0)
        self.assertEqual(len({e["chunk_cursor"] for e in lag_holds}), 1)
        self.assertEqual(len({e["read_idx"] for e in lag_holds}), 1)
        self.assertEqual(len({tuple(e["cmd"]) for e in lag_holds}), 1)
        resumed = next(e for e in events if e["event"] == "tick" and e["tick"] == 21)
        self.assertEqual(resumed["chunk_cursor"], lag_holds[-1]["chunk_cursor"] + 1)

    def sync_retry_setup(self, *extra):
        self.policy.metadata = dict(
            exp_name="test50", checkpoint_step=20000, action_horizon=50, policy_hz=30, action_dim=14,
            action_space="delta", prompt=rtc.DEFAULT_PROMPT, camera_keys=list(rtc.CAMERA_OBS_KEYS.values()),
            piper_rtc=dict(prefix_conditioning="soft-vjp-v1", hard_prefix_lock=False, attention_schedule="exp",
                           guidance_extent="all_remaining", num_steps=5, supports_jpeg_images=True),
        )
        self.policy.close = AsyncMock()
        self.policy.connect = AsyncMock(return_value=self.policy.metadata)

        async def stamped(**kwargs):
            async for snap in self._gripper_snapshots(lambda t: .099, lambda t: .099):
                # First snapshot after reconnect predates it. Only use subsequent frames.
                stamp = rtc.time.time_ns() // 1000 - (80_000 if snap.recv_ts_us == 2 else 0)
                for item in (*snap.images.values(), *snap.robots.values()):
                    item.obs_ts_us = stamp
                for image in snap.images.values():
                    image.rgb_frame.fill(snap.recv_ts_us)
                yield snap

        self.rollio.snapshot = stamped
        self.reply = ({"actions": np.zeros((50, 14), dtype=np.float32)}, 200.)
        return self.args("--no-rtc", "--require-fresh-inputs", "--execute", "--require-open-grippers",
                         "--sync-retry", "--action-horizon", "50", "--execute-steps", "1", "--ramp-steps", "0",
                         "--expected-exp-name", "test50", "--expected-checkpoint-step", "20000",
                         "--image-encoding", "raw", "--max-ticks", "2", "--sync-settle-ticks", "0", *extra)

    async def test_sync_retry_uses_new_frame_and_rechecks_feedback_before_publish(self):
        args = self.sync_retry_setup()
        self.policy.infer.side_effect = [self.reply, TimeoutError("late"), self.reply]
        self.assertEqual(await rtc.run_live_client(args), 0)
        self.policy.close.assert_awaited_once()
        self.policy.connect.assert_awaited_once()
        key = rtc.CAMERA_OBS_KEYS["third_person"]
        frames = [call.args[0][key][0, 0, 0] for call in self.policy.infer.await_args_list]
        self.assertEqual(frames, [0, 1, 3])
        self.assertEqual(self.rollio.publish_action.await_count, 8)
        _, events = self.read_logs("execute_sync")
        self.assertEqual([e["event"] for e in events if e["event"].startswith("sync_retry")],
                         ["sync_retry", "sync_retry_ready"])
        self.assertEqual([e["chunk_id"] for e in events if e["event"] == "tick"], [0, 1])

    async def test_sync_retry_stops_on_second_timeout(self):
        args = self.sync_retry_setup()
        self.policy.infer.side_effect = [self.reply, TimeoutError("first"), TimeoutError("second")]
        with self.assertRaisesRegex(TimeoutError, "second"):
            await rtc.run_live_client(args)
        self.policy.connect.assert_awaited_once()
        self.assertEqual(self.rollio.publish_action.await_count, 4)

    async def test_sync_retry_rejects_changed_model(self):
        args = self.sync_retry_setup()
        self.policy.connect.return_value = dict(self.policy.metadata, checkpoint_step=24999)
        self.policy.infer.side_effect = TimeoutError("late")
        with self.assertRaisesRegex(RuntimeError, "checkpoint_step"):
            await rtc.run_live_client(args)
        self.policy.infer.assert_awaited_once()
        self.rollio.publish_action.assert_not_awaited()

    async def test_sync_retry_rejects_arm_drift_after_reply(self):
        args = self.sync_retry_setup()
        snapshots = self.rollio.snapshot

        async def drift(**kwargs):
            async for snap in snapshots(**kwargs):
                if self.policy.infer.await_count >= 3:
                    # Inside the normal settling tolerance, outside the reconnect limit.
                    snap.robots["left/joint_position"].values[0] = .04
                yield snap

        self.rollio.snapshot = drift
        self.policy.infer.side_effect = [self.reply, TimeoutError("late"), self.reply]
        with self.assertRaisesRegex(RuntimeError, "drifted"):
            await rtc.run_live_client(args)
        self.assertEqual(self.rollio.publish_action.await_count, 4)

    async def test_sync_retry_opt_in_only(self):
        args = self.sync_retry_setup()
        args.sync_retry = False
        self.policy.infer.side_effect = TimeoutError("late")
        with self.assertRaisesRegex(TimeoutError, "late"):
            await rtc.run_live_client(args)
        self.policy.connect.assert_not_awaited()
        self.rollio.publish_action.assert_not_awaited()

    async def test_sync_stale_camera_blocks_startup_opening_and_inference(self):
        async def stale(**kwargs):
            async for snap in self._gripper_snapshots(lambda t: .027, lambda t: .099):
                snap.images["third_person"].obs_ts_us -= 300_000
                yield snap

        self.rollio.snapshot = stale
        args = self.args("--no-rtc", "--require-fresh-inputs", "--execute", "--require-open-grippers")
        with self.assertRaisesRegex(RuntimeError, "250 ms"):
            await rtc.run_live_client(args)
        self.rollio.publish_action.assert_not_awaited()
        self.policy.infer.assert_not_awaited()

    async def test_sync_dry_checks_fresh_inputs_without_publishing(self):
        self.rollio.snapshot = lambda **kw: self._gripper_snapshots(lambda t: .099, lambda t: .099)
        self.policy.infer.return_value = ({"actions": self._gentle_trajectory(50)}, 200.)
        self.policy.metadata["action_horizon"] = 50
        args = self.args("--no-rtc", "--require-fresh-inputs", "--dry-run", "--no-open-grippers-on-start",
                         "--action-horizon", "50", "--execute-steps", "8", "--max-ticks", "20", "--ramp-steps", "0")
        self.assertEqual(await rtc.run_live_client(args), 0)
        self.assertEqual(self.policy.infer.await_count, 2)
        self.rollio.publish_action.assert_not_awaited()

    async def test_sync_replans_at_step_limit_from_latest_obs_and_uses_first_row(self):
        self.policy.metadata["piper_rtc"]["protocol_version"] = 2
        requests = []

        async def snapshots(**kwargs):
            async for snapshot in self._snapshots(**kwargs):
                for side, offset in (("left", 0), ("right", 2)):
                    calls = self.rollio.publish_action.await_args_list
                    values = calls[-4 + offset].kwargs["values"] if calls else [0.] * 6
                    snapshot.robots[f"{side}/joint_position"].values = values
                yield snapshot

        self.rollio.snapshot = snapshots

        async def infer(payload, *, timeout_s):
            chunk = len(requests)
            requests.append(payload)
            rows = (chunk * 4 + np.arange(rtc.HORIZON)) / 100
            actions = np.zeros((rtc.HORIZON, rtc.ACTION_DIM))
            actions[:, 0] = actions[:, 7] = rows
            actions[:, 6] = -1.0
            actions[:, 13] = 1.0
            return {"actions": actions, "server_timing": {"infer_ms": 11.0}}, 20.0

        self.policy.infer.side_effect = infer
        args = self.args(
            "--no-rtc", "--execute", "--no-open-grippers-on-start", "--max-ticks", "8", "--execute-steps", "3",
            "--ramp-steps", "1", "--sync-settle-ticks", "0", "--sync-settle-velocity-rad-s", "1000000",
        )
        self.assertEqual(await rtc.run_live_client(args), 0)
        for payload, pose in zip(requests, (0, .02, .06), strict=True):
            self.assertNotIn("rtc", payload)
            self.assertAlmostEqual(payload["state"][0], pose)
            self.assertTrue(payload[rtc.CAMERA_OBS_KEYS["third_person"]].startswith(b"\xff\xd8"))

        commands = self.rollio.publish_action.await_args_list
        self.assertEqual(len(commands), 8 * 4)
        np.testing.assert_allclose(
            [entry.kwargs["values"][0] for entry in commands[::4]],
            [0, .01, .02, .04, .05, .06, .08, .09],
        )
        for tick, cmds in enumerate(zip(*(commands[i::4] for i in range(4)), strict=True)):
            self.assertEqual([cmd.args[0].channel for cmd in cmds], list(self.channels))
            self.assertEqual([cmd.kwargs["observation_recv_ts_us"] for cmd in cmds], [tick] * 4)
            self.assertEqual(cmds[1].kwargs["values"], [0.0])
            self.assertAlmostEqual(cmds[3].kwargs["values"][0], rtc.GRIPPER_MAX_M)
        self.assertRegex(self.output.getvalue(), r"\[chunk 2\] sync_chunk s=3 d=0 enc=.* rtt=20.0ms infer=11.0ms")
        self.assertIn("max_arm_delta_vs_state=0.00deg(L_J1) cam_age=n/a skew=n/a", self.output.getvalue())
        _, events = self.read_logs("execute_sync")
        chunks = [event for event in events if event["event"] == "chunk"]
        self.assertEqual([chunk["tick"] for chunk in chunks], [0, 3, 6])
        for chunk in chunks[1:]:
            self.assertAlmostEqual(chunk["boundary_step_deg"], np.rad2deg(.02), places=6)
        self.rollio.close.assert_awaited_once()
        self.policy_context.__aexit__.assert_awaited_once()

    async def test_sync_hold_preserves_grip_and_replans_from_latest_pose_and_image(self):
        async def snapshots(**kwargs):
            async for snapshot in self._snapshots(**kwargs):
                for side in ("left", "right"):
                    snapshot.robots[f"{side}/parallel_position"].values = [.028]
                    offset = 0 if side == "left" else 2
                    calls = self.rollio.publish_action.await_args_list
                    snapshot.robots[f"{side}/joint_position"].values = (
                        calls[-4 + offset].kwargs["values"] if calls else [0.] * 6
                    )
                for image in snapshot.images.values():
                    image.rgb_frame.fill(snapshot.recv_ts_us)
                yield snapshot

        async def infer(payload, *, timeout_s):
            actions = np.zeros((rtc.HORIZON, rtc.ACTION_DIM), dtype=np.float32)
            actions[:, 0] = actions[:, 7] = .08
            if self.policy.infer.await_count == 2:
                self.assertEqual(self.rollio.publish_action.await_count, 6 * 4)
                self.assertAlmostEqual(payload["state"][0], .08)
                self.assertAlmostEqual(payload["state"][7], .08)
                np.testing.assert_allclose(payload["state"][list(rtc.GRIPPER_INDICES)], .028)
                for key in rtc.CAMERA_OBS_KEYS.values():
                    self.assertTrue((payload[key] == 6).all())
            return {"actions": actions}, 20.

        self.rollio.snapshot = snapshots
        self.policy.infer.side_effect = infer
        args = self.args(
            "--no-rtc", "--execute", "--no-open-grippers-on-start", "--max-ticks", "7", "--execute-steps", "2",
            "--sync-settle-ticks", "2", "--ramp-steps", "0", "--max-joint-step-rad", ".03", "--image-encoding", "raw",
        )
        self.assertEqual(await rtc.run_live_client(args), 0)
        commands = self.rollio.publish_action.await_args_list
        for tick, value in ((0, .03), (1, .06), (2, .08), (3, .08), (4, .08), (5, .08), (6, .08)):
            for index in (0, 2):
                cmd = commands[tick * 4 + index]
                np.testing.assert_allclose(cmd.kwargs["values"], [value, 0, 0, 0, 0, 0], atol=1e-7)
                self.assertEqual(cmd.kwargs["observation_recv_ts_us"], tick)
            for index in (1, 3):
                self.assertEqual(commands[tick * 4 + index].kwargs["values"], [0.0])
        _, events = self.read_logs("execute_sync")
        self.assertEqual([e["read_idx"] for e in events if e["event"] in ("tick", "sync_follow")], [0, 0, 0, 1, 0])
        self.assertEqual([e["tick"] for e in events if e["event"] == "sync_hold"], [4, 5])
        self.assertEqual([e["tick"] for e in events if e["event"] == "chunk"], [0, 6])
        self.assertEqual(events[-1]["ticks"], 7)

    async def test_sync_following_timeout_stops_publishing_and_closes_clients(self):
        async def snapshots(**kwargs):
            async for snapshot in self._snapshots(**kwargs):
                if snapshot.recv_ts_us:
                    await asyncio.sleep(.15)
                for side in ("left", "right"):
                    snapshot.robots[f"{side}/joint_position"].values = [0.] * 6
                yield snapshot

        self.rollio.snapshot = snapshots
        actions = np.zeros((rtc.HORIZON, rtc.ACTION_DIM), dtype=np.float32)
        actions[:, 0] = .5
        self.policy.infer.return_value = ({"actions": actions}, 20.)
        args = self.args(
            "--no-rtc", "--execute", "--no-open-grippers-on-start", "--image-encoding", "raw",
            "--sync-follow-timeout", ".1", "--ramp-steps", "0",
        )
        with self.assertRaisesRegex(TimeoutError, "Synchronous following"):
            await rtc.run_live_client(args)
        self.assertEqual(self.policy.infer.await_count, 1)
        self.assertEqual(self.rollio.publish_action.await_count, 4)
        self.rollio.close.assert_awaited_once()
        self.policy_context.__aexit__.assert_awaited_once()
        _, events = self.read_logs("execute_sync")
        self.assertIn("Synchronous following", events[-1]["error"])

    async def test_live_logs_all_fields_flush_during_run_and_apply_default_step_limit(self):
        actions = np.zeros((rtc.HORIZON, rtc.ACTION_DIM))
        actions[:, 7] = 0.5
        self.policy.infer.return_value = ({"actions": actions, "server_timing": {"infer_ms": 11.0}}, 20.0)
        args = self.args("--skip-rtc-warmup", "--max-ticks", "17", "--execute-steps", "29", "--image-encoding", "raw")
        now_us = 1_800_000_000_000_000

        async def snapshots_with_timestamps(**kwargs):
            async for snapshot in self._snapshots(**kwargs):
                if snapshot.recv_ts_us in (1, 16):
                    text, events = self.read_logs("dryrun_rtc")
                    self.assertIn(f"dry-run tick={snapshot.recv_ts_us - 1}", text)
                    self.assertEqual(events[1]["event"], "chunk")
                    self.assertEqual(events[-1]["tick"], snapshot.recv_ts_us - 1)
                for robot in snapshot.robots.values():
                    robot.obs_ts_us = now_us - 10_000
                for image in snapshot.images.values():
                    image.obs_ts_us = now_us - 20_000
                yield snapshot

        self.rollio.snapshot = snapshots_with_timestamps
        with patch.object(rtc.time, "time", return_value=now_us / 1e6):
            self.assertEqual(await rtc.run_live_client(args), 0)
        _, events = self.read_logs("dryrun_rtc")
        self.assertEqual([event["event"] for event in events], ["start", "chunk"] + ["tick"] * 17 + ["stop"])
        start, chunk, *ticks, stop = events
        self.assertEqual(set(start), {"event", "ts", "args", "policy_meta", "wire_encoding", "image_backend"})
        self.assertEqual(start["args"]["log_dir"], str(self.log_dir))
        self.assertAlmostEqual(start["args"]["max_joint_step_rad"], 0.045)
        self.assertEqual(start["policy_meta"], self.policy.metadata)
        self.assertEqual((start["wire_encoding"], start["image_backend"]), ("raw", "raw"))
        self.assertEqual(set(chunk), {
            "event", "ts", "tick", "chunk_id", "mode", "s", "d", "d_hat", "enc_ms", "rtt_ms", "infer_ms",
            "prefix_lock_err", "roundtrip_passed", "hard_prefix_lock", "actual_r", "overlap_err_deg",
            "resumed_from_hold", "trajectory_scale", "weight_end", "plan_ms",
            "buffer_steps", "boundary_step_deg",
        })
        self.assertEqual((chunk["mode"], chunk["tick"], chunk["chunk_id"]), ("cold_start", 0, 0))
        self.assertEqual((chunk["rtt_ms"], chunk["infer_ms"]), (20.0, 11.0))
        self.assertIsNone(chunk["buffer_steps"])
        self.assertIsNone(chunk["plan_ms"])
        self.assertIsNone(chunk["boundary_step_deg"])
        for i, tick in enumerate(ticks):
            self.assertEqual(set(tick), {
                "event", "ts", "tick", "chunk_id", "read_idx", "state", "raw_target", "cmd",
                "max_arm_delta_deg", "worst_joint", "cam_age_ms", "skew_ms",
                "chunk_cursor", "hold_reason",
            })
            self.assertEqual((tick["tick"], tick["chunk_id"]), (i, 0))
            self.assertEqual((tick["cam_age_ms"], tick["skew_ms"]), (20.0, 10.0))
            for field in ("state", "raw_target", "cmd"):
                self.assertEqual(len(tick[field]), 14)
                self.assertTrue(all(isinstance(value, float) for value in tick[field]))
            self.assertEqual((tick["read_idx"], tick["chunk_cursor"]), (i, i + 1))
            self.assertAlmostEqual(tick["raw_target"][7], 0.5)
        # The startup ramp and limit apply to commands while raw rows advance every tick.
        self.assertLess(ticks[0]["cmd"][7], 0.045)
        self.assertGreater(ticks[0]["cmd"][7], 0.0)
        self.assertEqual(ticks[0]["worst_joint"], "R_J1")
        self.assertEqual(stop, {"event": "stop", "ts": now_us / 1e6, "ticks": 17, "error": None})
        self.assertIn("WARNING: At least one gripper is below 85%", self.output.getvalue())
        self.rollio.publish_action.assert_not_awaited()

    async def _assert_startup_gripper_opening(self, *, reached_threshold, opening_ticks):
        async def snapshots(**kwargs):
            async for snapshot in self._snapshots(**kwargs):
                tick = snapshot.recv_ts_us
                for side in ("left", "right"):
                    snapshot.robots[f"{side}/joint_position"].values = [.04 + tick / 100] * 6
                    snapshot.robots[f"{side}/parallel_position"].values = [.095 if tick and reached_threshold else 0.0]
                yield snapshot

        async def infer(payload, *, timeout_s):
            self.assertEqual(self.rollio.publish_action.await_count, opening_ticks * 4)
            np.testing.assert_allclose(payload["state"][list(rtc.ARM_INDICES)], .04 + opening_ticks / 100)
            np.testing.assert_allclose(payload["state"][list(rtc.GRIPPER_INDICES)], .095 if reached_threshold else 0.0)
            return {"actions": np.zeros((rtc.HORIZON, rtc.ACTION_DIM))}, 20.0

        self.rollio.snapshot = snapshots
        self.policy.infer.side_effect = infer
        args = self.args("--skip-rtc-warmup", "--execute", "--max-ticks", "1", "--image-encoding", "raw")
        self.assertEqual(await rtc.run_live_client(args), 0)
        commands = self.rollio.publish_action.await_args_list
        self.assertEqual(len(commands), (opening_ticks + 1) * 4)
        for tick in range(opening_ticks):
            for arm in (commands[4 * tick], commands[4 * tick + 2]):
                np.testing.assert_allclose(arm.kwargs["values"], .04)
                self.assertEqual(arm.kwargs["observation_recv_ts_us"], tick)
            for grip in (commands[4 * tick + 1], commands[4 * tick + 3]):
                np.testing.assert_allclose(grip.kwargs["values"], rtc.GRIPPER_MAX_M)
        _, events = self.read_logs("execute_rtc")
        self.assertEqual([e["event"] for e in events], ["start", "chunk", "tick", "stop"])
        self.assertEqual(events[-2]["tick"], 0)
        # Ramp starts at the measured post-opening gripper position.
        expected_anchor = 0.095 if reached_threshold else 0.0
        self.assertAlmostEqual(events[-2]["cmd"][6], expected_anchor * 14 / 15)

    async def test_startup_gripper_opening_sends_at_least_three_ticks_before_inference(self):
        await self._assert_startup_gripper_opening(reached_threshold=True, opening_ticks=3)

    async def test_startup_gripper_opening_stops_after_thirty_ticks(self):
        await self._assert_startup_gripper_opening(reached_threshold=False, opening_ticks=30)

    async def test_required_opening_blocks_policy_when_one_gripper_stays_below_threshold(self):
        async def snapshots(**kwargs):
            async for snapshot in self._snapshots(**kwargs):
                snapshot.robots["left/parallel_position"].values = [.095]
                snapshot.robots["right/parallel_position"].values = [.087]
                yield snapshot

        self.rollio.snapshot = snapshots
        args = self.args("--skip-rtc-warmup", "--execute", "--require-open-grippers",
                         "--max-ticks", "1", "--image-encoding", "raw")
        with self.assertRaisesRegex(RuntimeError, "did not reach 90%"):
            await rtc.run_live_client(args)
        self.policy.infer.assert_not_awaited()
        self.assertEqual(self.rollio.publish_action.await_count, 30 * 4)

    async def test_water_waits_for_stable_opening_and_last_decoded_camera_before_sync(self):
        async def snapshots(**kwargs):
            start = rtc.time.time_ns() // 1000 - 60_000
            async for snap in self._gripper_snapshots(lambda i: .092 if i < 3 else .0996, lambda i: .0997):
                i = snap.recv_ts_us
                for item in (*snap.robots.values(), *snap.images.values()):
                    item.obs_ts_us = start + i * 1000
                for image in snap.images.values():
                    image.rgb_frame.fill(i)
                if i in (8, 9):
                    snap.images["wrist_right"].rgb_frame = None
                yield snap

        self.rollio.snapshot = snapshots
        self.policy.infer.return_value = ({"actions": self._gentle_trajectory()}, 200.)
        args = self.args("--no-rtc", "--execute", "--require-open-grippers", "--water-cycle",
                         "--max-ticks", "1", "--image-encoding", "raw")
        self.assertEqual(await rtc.run_live_client(args), 0)
        self.policy.infer.assert_awaited_once()
        obs = self.policy.infer.await_args.args[0]
        self.assertEqual(obs[rtc.CAMERA_OBS_KEYS["wrist_right"]][0, 0, 0], 10)
        np.testing.assert_allclose(obs["state"][[6, 13]], [.0996, .0997])
        calls = self.rollio.publish_action.await_args_list
        self.assertEqual(len(calls), 11 * 4)
        for call in calls[:40]:
            expected = [.1] if call.args[0].channel.endswith("gripper") else [0.] * 6
            np.testing.assert_allclose(call.kwargs["values"], expected)
        _, events = self.read_logs("execute_sync")
        ready, = [e for e in events if e["event"] == "water_phase"]
        self.assertEqual((ready["phase"], ready["opening_ticks"]), ("ready", 10))
        self.assertGreater(min(ready["camera_ts_us"].values()), ready["stable_after_us"])
        self.assertEqual(events[-1]["ticks"], 1)

    async def test_water_opening_timeout_never_starts_policy(self):
        self.rollio.snapshot = lambda **kw: self._gripper_snapshots(lambda i: .0989, lambda i: .0997)
        args = self.args("--execute", "--require-open-grippers", "--water-cycle",
                         "--rtc-adaptive", "--skip-rtc-warmup", "--image-encoding", "raw")
        with self.assertRaisesRegex(RuntimeError, "Water startup timed out"):
            await rtc.run_live_client(args)
        self.policy.infer.assert_not_awaited()
        self.assertEqual(self.rollio.publish_action.await_count, 30 * 4)
        self.rollio.close.assert_awaited_once()

    async def _water_snapshots(self, **kwargs):
        # Five stable samples, then three normal ticks and five phases
        # with three fresh samples each. Never publish the completion tick.
        phases = [(0, 0, 0, .1, .1)] * 8
        for phase in [(2, 0, 0, .073, .1), (2, 2, -1, .073, .06), (2, 2, 0, .073, .1),
                      (2, 2, 0, .1, .1), (0, 0, 0, .1, .1)]:
            phases.extend([phase] * 3)
        start = rtc.time.time_ns() // 1000 - 60_000
        async for snap in self._snapshots():
            i = snap.recv_ts_us
            left, right, wrist, lg, rg = phases[i]
            snap.robots["left/joint_position"].values = [0, left, 0, 0, 0, 0]
            snap.robots["right/joint_position"].values = [0, right, 0, wrist, 0, 0]
            snap.robots["left/parallel_position"].values = [lg]
            snap.robots["right/parallel_position"].values = [rg]
            for item in (*snap.images.values(), *snap.robots.values()):
                item.obs_ts_us = start + i * 1000
            yield snap
            await asyncio.sleep(0)

    async def test_water_return_preempts_next_sync_request(self):
        # The fourth row can advance on the first Home sample. After one
        # settling tick, the third Home sample would start a second request.
        self.rollio.snapshot = self._water_snapshots
        actions = np.zeros((rtc.HORIZON, rtc.ACTION_DIM), dtype=np.float32)
        actions[:, [6, 13]] = .1
        self.policy.infer.return_value = ({"actions": actions}, 200.)
        args = self.args("--execute", "--require-open-grippers", "--water-cycle", "--no-rtc",
                         "--execute-steps", "4", "--sync-settle-ticks", "1", "--image-encoding", "raw")
        self.assertEqual(await rtc.run_live_client(args), 0)
        self.policy.infer.assert_awaited_once()
        self.assertEqual(self.rollio.publish_action.await_count, 17 * 4)
        _, events = self.read_logs("execute_sync")
        self.assertEqual(events[-3]["event"], "sync_hold")
        self.assertEqual(events[-2]["phase"], "complete")
        self.assertEqual(events[-1]["reason"], "water_cycle_complete")

    async def test_water_release_discards_ready_reply_and_waits_for_the_last_decoded_frame(self):
        old_reply = asyncio.Event()

        async def snapshots(**kwargs):
            async for snap in self._water_snapshots():
                i = snap.recv_ts_us
                for image in snap.images.values():
                    image.rgb_frame.fill(i)
                if i == 19:  # third both-open sample, exactly when the old reply arrives
                    old_reply.set()
                    await asyncio.sleep(0)
                if i == 20:
                    snap.images["wrist_left"].rgb_frame = None
                if i >= 20:  # tracking is caught up, but just outside the Home gate
                    snap.robots["left/joint_position"].values[0] = .15
                    snap.robots["left/parallel_position"].values = [.097]
                yield snap

        async def infer(payload, *, timeout_s):
            actions = np.zeros((rtc.HORIZON, rtc.ACTION_DIM), dtype=np.float32)
            actions[:, 13] = .1
            if "rtc" in payload:
                await old_reply.wait()
                actions[:, 0] = -.8  # stale arm motion as well as a stale close
                return rtc_reply(actions, payload), 200.
            if self.policy.infer.await_count == 1:
                actions[:, 6] = .1
            else:
                actions[:, 13] = .096
            return {"actions": actions}, 200.

        self.rollio.snapshot = snapshots
        self.policy.infer.side_effect = infer
        args = self.args("--execute", "--require-open-grippers", "--water-cycle", "--rtc-adaptive",
                         "--skip-rtc-warmup", "--execute-steps", "1", "--image-encoding", "raw",
                         "--max-ticks", "18")
        self.assertEqual(await rtc.run_live_client(args), 0)
        requests = [call.args[0] for call in self.policy.infer.await_args_list]
        self.assertEqual(["rtc" in obs for obs in requests], [False, True, False])
        self.assertAlmostEqual(requests[-1]["state"][6], .097)
        for key in rtc.CAMERA_OBS_KEYS.values():
            self.assertEqual(requests[-1][key][0, 0, 0], 21)
        _, events = self.read_logs("execute_rtc")
        latch, = [e for e in events if e["event"] == "water_release_latched"]
        self.assertEqual((latch["tick"], latch["discarded_request_tick"]), (14, 1))
        dispatch, = [e for e in events if e.get("reason") == "water_release"]
        self.assertEqual(dispatch["tick"], 16)
        self.assertGreater(dispatch["oldest_us"], latch["after_us"])
        chunks = [e for e in events if e["event"] == "chunk"]
        self.assertEqual([e["mode"] for e in chunks], ["cold_start", "water_release_replan"])
        self.assertEqual(chunks[-1]["predicted_left_m"], [0.] * rtc.HORIZON)
        tail = [e for e in events if "cmd" in e and e["tick"] >= latch["tick"]]
        self.assertEqual([e["event"] for e in tail], ["water_release_hold"] * 3 + ["tick"])
        self.assertTrue(all(e["cmd"][0] == 0 and e["cmd"][6] >= .099 for e in tail))
        self.assertAlmostEqual(tail[-1]["cmd"][13], .096)

    async def test_water_return_cancels_pending_rtc_before_any_new_action(self):
        cancelled = asyncio.Event()

        async def infer(payload, *, timeout_s):
            if "rtc" not in payload:
                return {"actions": self._gentle_trajectory()}, 200.
            try:
                await asyncio.Future()
            finally:
                cancelled.set()

        self.rollio.snapshot = self._water_snapshots
        self.policy.infer.side_effect = infer
        args = self.args("--execute", "--require-open-grippers", "--water-cycle", "--rtc-adaptive",
                         "--skip-rtc-warmup", "--execute-steps", "1", "--image-encoding", "raw")
        self.assertEqual(await rtc.run_live_client(args), 0)
        self.assertTrue(cancelled.is_set())
        self.assertEqual(self.policy.infer.await_count, 2)
        self.assertEqual(self.rollio.publish_action.await_count, 17 * 4)
        self.rollio.close.assert_awaited_once()
        _, events = self.read_logs("execute_rtc")
        self.assertEqual([e["phase"] for e in events if e["event"] == "water_phase"],
                         ["ready", "cup_held", "pouring", "bottle_released", "both_released", "complete"])
        self.assertEqual(events[-1]["reason"], "water_cycle_complete")
        self.assertEqual(events[-1]["ticks"], 17)
        self.assertIsNone(events[-1]["error"])

    async def test_no_log_file_skips_creating_log_directory(self):
        self.policy.infer.return_value = ({"actions": np.zeros((rtc.HORIZON, rtc.ACTION_DIM))}, 10.0)
        args = self.args("--skip-rtc-warmup", "--no-log-file", "--max-ticks", "1", "--image-encoding", "raw")
        self.assertEqual(await rtc.run_live_client(args), 0)
        self.assertFalse(self.log_dir.exists())
        self.assertIn("dry-run tick=0", self.output.getvalue())

    async def test_policy_connection_failure_logs_start_and_stop(self):
        self.policy_context.__aenter__.side_effect = ConnectionError("mock connection refused")
        with self.assertRaisesRegex(ConnectionError, "mock connection refused"):
            await rtc.run_live_client(self.args())
        text, events = self.read_logs("dryrun_rtc")
        self.assertIn("Run stopped after 0 ticks: ConnectionError: mock connection refused", text)
        self.assertEqual([event["event"] for event in events], ["start", "stop"])
        self.assertIsNone(events[0]["policy_meta"])
        self.assertIsNone(events[0]["wire_encoding"])
        self.assertIsNone(events[0]["image_backend"])
        self.assertEqual(events[1]["error"], "ConnectionError: mock connection refused")

    async def test_rtc_timeout_stops_commands_and_closes_both_clients(self):
        request_failed = asyncio.Event()
        self.wait_at_tick[3] = request_failed

        async def infer(payload, *, timeout_s):
            if "rtc" in payload:
                request_failed.set()
                raise TimeoutError("Policy inference timed out")
            return {"actions": np.zeros((rtc.HORIZON, rtc.ACTION_DIM))}, 10.0

        self.policy.infer.side_effect = infer
        args = self.args(
            "--skip-rtc-warmup",
            "--execute",
            "--no-open-grippers-on-start",
            "--execute-steps",
            "2",
            "--initial-delay",
            "2",
            "--image-encoding",
            "raw",
        )
        with self.assertRaisesRegex(TimeoutError, "Policy inference timed out"):
            await rtc.run_live_client(args)
        self.assertEqual(self.rollio.publish_action.await_count, 3 * 4)
        self.rollio.close.assert_awaited_once()
        self.policy_context.__aexit__.assert_awaited_once()
        text, events = self.read_logs("execute_rtc")
        self.assertIn("Run stopped after 3 ticks: TimeoutError: Policy inference timed out", text)
        stop = events[-1]
        self.assertEqual((stop["event"], stop["ticks"], stop["error"]), ("stop", 3, "TimeoutError: Policy inference timed out"))

    async def _assert_async_blend(self, actual_r, blend_steps):
        s = 4
        harvest_tick = s + actual_r
        self.policy.metadata["piper_rtc"]["protocol_version"] = 2
        old = np.zeros((rtc.HORIZON, rtc.ACTION_DIM), dtype=np.float32)
        old[:, rtc.ARM_INDICES] = (np.arange(rtc.HORIZON) * .001)[:, None]
        new = old.copy() + np.deg2rad(10.0)
        new[:, rtc.GRIPPER_INDICES] = .06
        requests = []
        started, release = asyncio.Event(), asyncio.Event()
        self.wait_at_tick = {s + 1: started}

        async def snapshots(**kwargs):
            async for snapshot in self._snapshots(**kwargs):
                if snapshot.recv_ts_us == harvest_tick:
                    self.assertEqual(self.rollio.publish_action.await_count, harvest_tick * 4)
                    release.set()
                    await asyncio.sleep(0)
                yield snapshot

        async def wire_infer(client, obs, *rest):
            requests.append(obs)
            if len(requests) == 1:
                return {"actions": old}, 5., 20.
            started.set()
            await release.wait()
            return {"actions": new}, 5., 20.

        self.rollio.snapshot = snapshots
        args = self.args(
            "--async-blend", "--execute", "--no-open-grippers-on-start", "--execute-steps", str(s),
            "--chunk-blend-steps", str(blend_steps),
            "--max-ticks", str(harvest_tick + 1), "--image-encoding", "raw",
        )
        with patch.object(rtc, "_infer_wire_observation", side_effect=wire_infer):
            self.assertEqual(await rtc.run_live_client(args), 0)
        self.assertEqual(len(requests), 2)
        self.assertTrue(all("rtc" not in obs for obs in requests))
        self.assertAlmostEqual(requests[1]["state"][0], s / 100)
        _, events = self.read_logs("execute_async_blend")
        ticks = [e for e in events if e["event"] == "tick"]
        for tick in range(s, harvest_tick):
            np.testing.assert_allclose(ticks[tick]["raw_target"], old[min(tick, rtc.HORIZON - 1)])
        if actual_r < rtc.HORIZON:
            expected_idx = actual_r
            expected = rtc._blend_chunk_arm_transition(new, old[s:], actual_r, max(1, blend_steps))
        else:
            expected_idx = 0
            expected = rtc._blend_chunk_arm_transition(new, old[-1:], 0, blend_steps)
        self.assertEqual(ticks[-1]["read_idx"], expected_idx)
        np.testing.assert_allclose(ticks[-1]["raw_target"], expected[expected_idx])
        self.assertAlmostEqual(ticks[-1]["raw_target"][6], .06)
        chunk = next(e for e in events if e["event"] == "chunk" and e["chunk_id"] == 1)
        self.assertEqual((chunk["mode"], chunk["actual_r"]), ("async_blend", actual_r))
        self.assertLess(chunk["boundary_step_deg"], chunk["pre_blend_cliff_deg"])

    async def test_async_blend_continues_old_chunk_and_aligns_reply(self):
        await self._assert_async_blend(actual_r=3, blend_steps=0)

    async def test_async_blend_restarts_expired_reply_from_row_zero(self):
        await self._assert_async_blend(actual_r=rtc.HORIZON, blend_steps=6)

    async def _assert_probe_without_rtc(self, mode_arg, mode_name, execute_steps):
        self.policy.metadata = {}
        self.policy.infer.return_value = ({"actions": np.zeros((rtc.HORIZON, rtc.ACTION_DIM))}, 20.0)
        args = self.args("--probe-server", mode_arg, "--execute-steps", str(execute_steps))
        with patch.object(rtc, "_build_probe_observation", return_value=({}, "synthetic")):
            self.assertEqual(await rtc.run_probe_server(args), 0)
        self.assertEqual(self.policy.infer.await_count, 3)
        self.assertFalse(self.log_dir.exists())
        for call in self.policy.infer.await_args_list:
            self.assertNotIn("rtc", call.args[0])
        summary = json.loads(self.output.getvalue().split("PROBE_SUMMARY ")[1])
        self.assertEqual([call["mode"] for call in summary["calls"]], [mode_name] * 3)

    async def test_sync_probe_accepts_full_horizon_without_rtc_metadata(self):
        await self._assert_probe_without_rtc("--no-rtc", "sync_chunk", rtc.HORIZON)

    async def test_async_blend_probe_sends_three_unguided_requests(self):
        await self._assert_probe_without_rtc("--async-blend", "async_blend", rtc.HORIZON - 1)

    async def test_guided_probe_still_uses_fixed_delay_and_checks_prefix(self):
        actions = np.zeros((rtc.HORIZON, rtc.ACTION_DIM), dtype=np.float32)
        async def infer(payload, *, timeout_s):
            reply = rtc_reply(actions, payload, hard=True) if "rtc" in payload else {"actions": actions}
            return reply, 20.0

        self.policy.infer.side_effect = infer
        args = self.args("--probe-server", "--initial-delay", "4", "--image-encoding", "raw")
        with patch.object(rtc, "_build_probe_observation", side_effect=lambda *a, **kw: ({}, "synthetic")):
            self.assertEqual(await rtc.run_probe_server(args), 0)
        summary = json.loads(self.output.getvalue().split("PROBE_SUMMARY ")[1])
        self.assertEqual([call["mode"] for call in summary["calls"]], ["cold_start", "rtc_v3", "rtc_v3"])
        for call in summary["calls"][1:]:
            self.assertEqual((call["inference_delay"], call["prefix_lock_err"]), (4, 0.0))
            self.assertTrue(call["roundtrip_passed"])

    async def test_soft_probe_is_default_and_tracks_prefix_error(self):
        self.policy.metadata["piper_rtc"]["prefix_conditioning"] = "soft-vjp-v1"
        self.policy.metadata["piper_rtc"]["hard_prefix_lock"] = False
        actions = np.zeros((rtc.HORIZON, rtc.ACTION_DIM), dtype=np.float32)
        shifted = actions + .02
        with patch.object(rtc, "_build_probe_observation", return_value=({}, "synthetic")):
            with self.assertRaisesRegex(RuntimeError, "require-hard-lock"):
                await rtc.run_probe_server(self.args("--probe-server", "--require-hard-lock", "--image-encoding", "raw"))

        async def infer(payload, *, timeout_s):
            if "rtc" not in payload:
                return {"actions": actions}, 20.0
            output = shifted if self.policy.infer.await_count == 2 else actions
            return rtc_reply(output, payload), 20.0

        self.policy.infer.side_effect = infer
        args = self.args("--probe-server", "--image-encoding", "raw")
        with patch.object(rtc, "_build_probe_observation", return_value=({}, "synthetic")):
            self.assertEqual(await rtc.run_probe_server(args), 0)
        calls = json.loads(self.output.getvalue().split("PROBE_SUMMARY ")[1])["calls"]
        for call in calls[1:]:
            self.assertIs(call["hard_prefix_lock"], False)
            self.assertAlmostEqual(call["prefix_lock_err"], .02)
            self.assertGreater(call["boundary_step_deg"], 0.0)

    async def test_probe_rejects_hard_prefix_drift_and_non_boolean_roundtrip(self):
        self.policy.metadata["piper_rtc"]["hard_prefix_lock"] = False
        actions = np.zeros((rtc.HORIZON, rtc.ACTION_DIM), dtype=np.float32)
        args = self.args("--probe-server", "--image-encoding", "raw")
        for status, expected in (
            ({"hard_prefix_lock": True, "roundtrip_passed": True}, "RTC committed prefix drifted"),
            ({"roundtrip_passed": 1}, "RTC roundtrip check failed"),
        ):
            with self.subTest(status=status):
                async def infer(payload, *, timeout_s):
                    if "rtc" not in payload:
                        return {"actions": actions}, 20.0
                    reply = rtc_reply(actions + .02, payload, hard=True)
                    reply["rtc_status"].update(status)
                    return reply, 20.0

                self.policy.infer.side_effect = infer
                with patch.object(rtc, "_build_probe_observation", return_value=({}, "synthetic")):
                    with self.assertRaisesRegex(RuntimeError, expected):
                        await rtc.run_probe_server(args)

    async def test_live_loop_auto_negotiates_server_horizon_50(self):
        self.policy.metadata = {
            "action_horizon": 50,
            "action_dim": rtc.ACTION_DIM,
            "piper_rtc": {
                "protocol_version": 3,
                "horizon": 50,
                "prefix_conditioning": "flow-bridge-v1",
                "hard_prefix_lock": True,
                "supports_jpeg_images": True,
            },
        }
        requests = []
        ready = [asyncio.Event(), asyncio.Event()]
        self.wait_at_tick = {26: ready[1]}
        actions50 = self._gentle_trajectory(horizon=50, amp=0.10)

        async def infer(payload, *, timeout_s):
            idx = len(requests)
            requests.append(payload)
            if idx < len(ready):
                ready[idx].set()
            if "rtc" in payload:
                prev = payload["rtc"]["previous_actions"]
                d = payload["rtc"]["inference_delay"]
                out = np.vstack([prev[:d], actions50[d:]]).astype(np.float32)
            else:
                out = actions50.copy()
            return (rtc_reply(out, payload, hard=True) if "rtc" in payload else {"actions": out}), 15.0

        self.policy.infer.side_effect = infer
        args = self.args(
            "--skip-rtc-warmup",
            "--max-ticks",
            "28",
            "--action-horizon",
            "50",
            "--execute-steps",
            "25",
            "--initial-delay",
            "5",
            "--image-encoding",
            "raw",
        )
        self.assertEqual(await rtc.run_live_client(args), 0)
        self.assertEqual(requests[1]["rtc"]["previous_actions"].shape, (50 - 25, rtc.ACTION_DIM))
        _, events = self.read_logs("dryrun_rtc")
        ticks = [event for event in events if event["event"] == "tick"]
        self.assertEqual(len(ticks), 28)
        self.assertIn("horizon=50", self.output.getvalue())


if __name__ == "__main__":
    unittest.main()
