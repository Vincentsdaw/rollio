"""Offline book/cup scheduler tests. No robot or policy connections."""

import asyncio
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, Mock, patch

import numpy as np

from scripts import compare_piper_pi05_rtc as compare
from scripts import run_piper_pi05_rtc_client as rtc


class LauncherTests(unittest.TestCase):
    def test_direct_preserves_trained_profile_and_operator_checks(self):
        config = compare.ROOT / "config/piper-pi05-book-cup-h50-trained-rtc.json"
        task = compare.load_task(config)
        with TemporaryDirectory() as directory, patch.object(compare, "LOGS", Path(directory)), \
                patch("builtins.print"), patch("builtins.input") as confirm, patch.object(compare.os, "execvp") as launch:
            for mode, flags, ticks in (("dry", [], 300), ("live", ["--adaptive"], 2700),
                                       ("live", ["--continuous"], None)):
                argv = ["compare", mode, "4", "--direct", "--task-config", str(config), *flags]
                with self.subTest(argv=argv), patch("sys.argv", argv):
                    confirm.reset_mock()
                    launch.reset_mock()
                    confirm.return_value = "LIVE 4"
                    compare.main()
                    launch.assert_called_once()
                    command = launch.call_args.args[1]
                    options = command[command.index(str(compare.CLIENT)) + 1:]
                    args = rtc.parse_args(options)
                    self.assertEqual((rtc._inference_mode(args), args.rtc_trajectory), ("rtc_v3", "direct"))
                    self.assertTrue(args.rtc_adaptive and args.training_rtc)
                    self.assertFalse(args.rtc_smooth_waypoints or args.rtc_faster_overlap)
                    self.assertNotIn("--rtc-retime-relaxation", options)
                    self.assertEqual((args.action_horizon, args.execute_steps, args.max_ticks), (50, 4, ticks))
                    self.assertEqual(args.expected_checkpoint_step, task["checkpoint_step"])
                    self.assertEqual(args.expected_exp_name, task["exp_name"])
                    self.assertEqual(args.log_dir.name, "s4_direct")
                    self.assertEqual(args.execute, mode == "live")
                    self.assertEqual(args.require_open_grippers, mode == "live")
                    self.assertEqual(args.open_grippers_on_start, mode == "live")
                    self.assertEqual(confirm.called, mode == "live")
            with patch("sys.argv", ["compare", "live", "4", "--direct", "--task-config", str(config)]):
                launch.reset_mock()
                confirm.return_value = "LIVE 8"
                self.assertEqual(compare.main(), 1)
                launch.assert_not_called()

    def test_direct_rejects_conflicting_modes(self):
        for flags in (["--sync"], ["--adaptive", "--legacy-timing"], ["--sync-retry"], ["--fast-c2"]):
            with self.subTest(flags=flags), patch("sys.argv", ["compare", "live", "4", "--direct", *flags]), \
                    patch("sys.stderr"), patch("builtins.input") as confirm, self.assertRaises(SystemExit) as exc:
                compare.main()
            self.assertEqual(exc.exception.code, 2)
            confirm.assert_not_called()
        for flags in (["--no-rtc"], ["--async-blend"], ["--rtc-faster-overlap"],
                      ["--rtc-smooth-waypoints"], ["--rtc-retime-relaxation", "0.7"]):
            with self.subTest(flags=flags), patch("sys.stderr"), self.assertRaises(SystemExit):
                rtc.parse_args(["--rtc-trajectory", "direct", "--rtc-adaptive", *flags])

    def test_direct_summary_is_separate_from_c2(self):
        with TemporaryDirectory() as directory, patch.object(compare, "LOGS", Path(directory)), \
                patch.object(compare, "summarize") as summarize:
            for name in ("s4_direct", "s4_adaptive_r070", "s4_adaptive_fast", "s4_sync", "s8_direct"):
                group = Path(directory) / name
                group.mkdir()
                (group / "run_test.jsonl").touch()
            for flags, expected in (
                (["--direct"], ["s4_direct"]),
                (["--adaptive", "--direct"], ["s4_direct"]),
                (["--fast-c2"], ["s4_adaptive_fast"]),
                (["--adaptive", "--fast-c2"], ["s4_adaptive_fast"]),
                (["--adaptive"], ["s4_adaptive_r070", "s4_adaptive_fast"]),
            ):
                with self.subTest(flags=flags), patch("sys.argv", ["compare", "summary", "4", *flags]):
                    summarize.reset_mock()
                    compare.main()
                    called_paths = [call.args[0] for call in summarize.call_args_list]
                    self.assertCountEqual(called_paths, [Path(directory) / name / "run_test.jsonl" for name in expected])

    def test_fast_c2_preserves_profile_and_supports_accel_override(self):
        config = compare.ROOT / "config/piper-pi05-book-cup-h50-trained-rtc.json"
        task = compare.load_task(config)
        with TemporaryDirectory() as directory, patch.object(compare, "LOGS", Path(directory)), \
                patch("builtins.print"), patch("builtins.input") as confirm, patch.object(compare.os, "execvp") as launch:
            for mode, flags, ticks, expected_accel in (
                ("dry", ["--fast-c2"], 300, 6.0),
                ("live", ["--adaptive", "--fast-c2"], 2700, 6.0),
                ("live", ["--fast-c2", "--c2-accel", "7.5"], 2700, 7.5),
            ):
                argv = ["compare", mode, "8", "--task-config", str(config), *flags]
                with self.subTest(argv=argv), patch("sys.argv", argv):
                    confirm.reset_mock()
                    launch.reset_mock()
                    confirm.return_value = "LIVE 8"
                    compare.main()
                    launch.assert_called_once()
                    command = launch.call_args.args[1]
                    options = command[command.index(str(compare.CLIENT)) + 1:]
                    args = rtc.parse_args(options)
                    self.assertEqual((rtc._inference_mode(args), args.rtc_trajectory), ("rtc_v3", "c2"))
                    self.assertTrue(args.rtc_adaptive and args.training_rtc)
                    self.assertTrue(args.rtc_faster_overlap and args.rtc_smooth_waypoints)
                    self.assertEqual(args.rtc_retime_relaxation, 0.7)
                    self.assertEqual(args.rtc_c2_acceleration, expected_accel)
                    self.assertEqual(args.rtc_c2_gripper_speed, 0.45)
                    self.assertEqual(args.rtc_c2_gripper_acceleration, 3.5)
                    self.assertEqual(args.rtc_c2_smooth_max_rad, 0.015)
                    self.assertEqual((args.action_horizon, args.execute_steps, args.max_ticks), (50, 8, ticks))
                    self.assertEqual(args.expected_checkpoint_step, task["checkpoint_step"])
                    self.assertEqual(args.log_dir.name, "s8_adaptive_fast")
                    self.assertEqual(confirm.called, mode == "live")

    def test_fast_c2_rejects_conflicting_modes_and_invalid_accel(self):
        for flags in (
            ["--fast-c2", "--direct"],
            ["--fast-c2", "--sync"],
            ["--fast-c2", "--adaptive", "--legacy-timing"],
            ["--fast-c2", "--sync-retry"],
            ["--c2-accel", "5.0"],
            ["--fast-c2", "--c2-accel", "0"],
            ["--fast-c2", "--c2-accel", "-1"],
        ):
            with self.subTest(flags=flags), patch("sys.argv", ["compare", "live", "8", *flags]), \
                    patch("sys.stderr"), patch("builtins.input") as confirm, self.assertRaises(SystemExit) as exc:
                compare.main()
            self.assertEqual(exc.exception.code, 2)
            confirm.assert_not_called()
        for base in (["--rtc-trajectory", "direct", "--rtc-adaptive"], ["--no-rtc"], ["--async-blend"]):
            for opt in (
                ["--rtc-c2-acceleration", "6.0"],
                ["--rtc-c2-gripper-speed", "0.45"],
                ["--rtc-c2-gripper-acceleration", "3.5"],
                ["--rtc-c2-smooth-max-rad", "0.015"],
            ):
                with self.subTest(base=base, opt=opt), patch("sys.stderr"), self.assertRaises(SystemExit):
                    rtc.parse_args([*base, *opt])
        for opt in (
            ["--rtc-c2-acceleration", "0"],
            ["--rtc-c2-gripper-speed", "-0.1"],
            ["--rtc-c2-gripper-acceleration", "0"],
            ["--rtc-c2-smooth-max-rad", "-0.001"],
        ):
            with self.subTest(opt=opt), patch("sys.stderr"), self.assertRaises(SystemExit):
                rtc.parse_args(["--rtc-trajectory", "c2", "--rtc-adaptive", *opt])

    def test_sync_launch_keeps_task_checks_and_operator_gates(self):
        task = compare.load_task(compare.ROOT / "config/piper-pi05-book-cup-h50-aligned.json")
        task["checkpoint_step"] = 20000
        with TemporaryDirectory() as directory, patch.object(compare, "LOGS", Path(directory)), \
                patch.object(compare, "load_task", return_value=task), patch("builtins.print"), \
                patch("builtins.input", return_value="LIVE 8") as confirm, patch.object(compare.os, "execvp") as launch:
            for mode, steps, flags, ticks in (
                ("dry", 8, [], 300), ("live", 8, [], 300), ("live", 8, ["--continuous"], None),
                ("dry", 30, ["--sync-retry"], 300), ("live", 30, ["--sync-retry"], 300),
                ("dry", 40, [], 300), ("live", 40, ["--continuous"], None),
            ):
                argv = ["compare", mode, str(steps), "--sync", *flags]
                with self.subTest(argv=argv), patch("sys.argv", argv):
                    confirm.reset_mock()
                    confirm.return_value = f"LIVE {steps}"
                    launch.reset_mock()
                    compare.main()
                    launch.assert_called_once()
                    command = launch.call_args.args[1]
                    args = rtc.parse_args(command[command.index(str(compare.CLIENT)) + 1:])
                    self.assertEqual(rtc._inference_mode(args), "sync_chunk")
                    self.assertTrue(args.require_fresh_inputs)
                    self.assertEqual(args.sync_retry, "--sync-retry" in flags)
                    self.assertEqual(args.infer_timeout, 1.5)
                    self.assertFalse(args.rtc_adaptive or args.rtc_faster_overlap or args.rtc_smooth_waypoints)
                    self.assertEqual((args.action_horizon, args.execute_steps, args.expected_checkpoint_step), (50, steps, 20000))
                    self.assertEqual(args.expected_exp_name, task["exp_name"])
                    self.assertEqual(args.max_ticks, ticks)
                    self.assertEqual(Path(args.log_dir).name, f"s{steps}_sync")
                    self.assertEqual(args.execute, mode == "live")
                    self.assertEqual(args.require_open_grippers, mode == "live")
                    self.assertEqual(args.open_grippers_on_start, mode == "live")
                    self.assertEqual(confirm.called, mode == "live")

    def test_ww_water_h50_task_config_and_client_args(self):
        task = compare.load_task(compare.ROOT / "config/piper-pi05-ww-water-h50.json")
        argv = compare.client_args(8, False, compare.LOGS, adaptive=True, task=task)
        self.assertNotIn("--training-rtc", argv)
        args = rtc.parse_args(argv)
        self.assertEqual(args.action_horizon, 50)
        self.assertEqual(args.expected_checkpoint_step, 19999)
        self.assertEqual(args.expected_exp_name, "full_delta_h50_ww_water_fp32_20k_seed42")
        self.assertEqual(args.prompt, "Pick up the mineral water bottle on the table and pour water into the cup")
        self.assertFalse(args.training_rtc)
        sync_argv = compare.client_args(8, False, compare.LOGS, sync=True, task=task)
        self.assertNotIn("--training-rtc", sync_argv)

    def test_trimmed_water_h50_task_args(self):
        task = compare.load_task(compare.ROOT / "config/piper-pi05-ww-water-h50-trimmed.json")
        for sync in (False, True):
            args = rtc.parse_args(compare.client_args(8, False, compare.LOGS, adaptive=not sync, sync=sync, task=task))
            self.assertEqual((args.action_horizon, args.expected_checkpoint_step), (50, 9999))
            self.assertEqual(args.expected_exp_name, "full_delta_h50_ww_water_trimmed_fp32_10k_seed42")
            self.assertFalse(args.training_rtc)

    def test_long_segments_require_sync_and_sufficient_horizon(self):
        args = rtc.parse_args(compare.client_args(30, False, compare.LOGS, sync=True))
        self.assertEqual((args.action_horizon, args.execute_steps), (30, 30))
        for flags in (["40", "--sync"], ["30"], ["40", "--adaptive"], ["8", "--adaptive", "--sync-retry"]):
            with self.subTest(flags=flags), patch("sys.argv", ["compare", "live", *flags]), \
                    patch("sys.stderr"), patch("builtins.input") as confirm, self.assertRaises(SystemExit) as exc:
                compare.main()
            self.assertEqual(exc.exception.code, 2)
            confirm.assert_not_called()

    def test_sync_rejects_rtc_options_before_confirmation(self):
        for flags in (["--adaptive"], ["--legacy-timing"],
                      ["--task-config", str(compare.ROOT / "config/piper-pi05-book-cup-h50-trained-rtc.json")]):
            with self.subTest(flags=flags), patch("sys.argv", ["compare", "live", "8", "--sync", *flags]), \
                    patch("sys.stderr"), patch("builtins.input") as confirm, self.assertRaises(SystemExit) as exc:
                compare.main()
            self.assertEqual(exc.exception.code, 2)
            confirm.assert_not_called()

    def test_sync_summary_separates_waiting_from_tracking(self):
        with TemporaryDirectory() as directory, patch.object(compare, "LOGS", Path(directory)), \
                patch("sys.argv", ["compare", "summary", "8", "--sync"]), patch("builtins.print") as output:
            for name in ("s8_sync", "s8_adaptive_r070"):
                group = Path(directory) / name
                group.mkdir()
                (group / "run_test.jsonl").write_text(
                    '{"event":"start","args":{"no_rtc":true,"execute_steps":8}}\n'
                    '{"event":"chunk","mode":"sync_chunk","chunk_id":0,"rtt_ms":432}\n'
                    '{"event":"sync_follow","cmd":[],"ts":1}\n'
                    '{"event":"sync_hold","cmd":[],"ts":2}\n'
                )
            compare.main()
            output.assert_called_once()
            self.assertIn("推理块=1  跟随等待tick=1  持位tick=1  RTT P50/P95=432.00/432.00ms", output.call_args.args[0])

    def test_continuous_only_removes_live_tick_limit(self):
        with TemporaryDirectory() as directory, patch.object(compare, "LOGS", Path(directory)), \
                patch("builtins.input", return_value="LIVE 8"), patch("builtins.print"), \
                patch.object(compare.os, "execvp") as launch:
            for flags, ticks in (([], 2700), (["--seconds", "180"], 5400), (["--continuous"], None)):
                with self.subTest(flags=flags), patch("sys.argv", ["compare", "live", "8", "--adaptive", *flags]):
                    launch.reset_mock()
                    compare.main()
                    launch.assert_called_once()
                    command = launch.call_args.args[1]
                    args = rtc.parse_args(command[command.index(str(compare.CLIENT)) + 1:])
                    self.assertEqual(args.max_ticks, ticks)
                    self.assertTrue(args.execute and args.rtc_adaptive and args.require_open_grippers)
                    self.assertEqual(args.execute_steps, 8)
            with patch("sys.argv", ["compare", "live", "8", "--continuous"]), patch("builtins.input", return_value=""):
                launch.reset_mock()
                self.assertEqual(compare.main(), 1)
                launch.assert_not_called()

    def test_continuous_requires_live_without_seconds(self):
        for mode in (["dry"], ["summary"], ["live", "--seconds", "180"]):
            argv = ["compare", mode[0], "8", "--continuous", *mode[1:]]
            with self.subTest(argv=argv), patch("sys.argv", argv), patch("sys.stderr"), self.assertRaises(SystemExit) as exc:
                compare.main()
            self.assertEqual(exc.exception.code, 2)


class DirectTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.state = np.zeros(14, dtype=np.float32)
        self.state[[6, 13]] = 0.097
        self.actions = np.tile(self.state, (50, 1))
        self.actions[:, 0] = np.arange(50) * 0.001
        self.infer = AsyncMock(return_value=({"actions": self.actions}, 1, 200))
        self.log = Mock()
        task = compare.load_task(compare.ROOT / "config/piper-pi05-book-cup-h50-trained-rtc.json")
        args = rtc.parse_args(compare.client_args(4, True, compare.LOGS, direct=True, task=task))
        self.runner = rtc._RtcV3Runner(
            args, horizon=50, s_min=4, d_init=6, nominal_delay_steps=6, hard_prefix_lock=True,
            infer_chunk=self.infer, run_log=self.log, print_line=Mock(),
        )
        self.runner._install_trajectory = Mock(side_effect=AssertionError("unexpected C2 planning"))
        self.addAsyncCleanup(self.runner.close)

    async def test_early_trained_reply_skips_consumed_rows_then_executes_first_free_row(self):
        r = self.runner
        r.wall_delays.append(0.29)  # 8 complete rows, a margin tick, and the row in progress
        for tick in range(4):
            raw, _, _, idx, _ = await r.step(tick, self.state, {}, oldest_us=1)
            np.testing.assert_array_equal(raw, self.actions[tick])
            self.assertEqual(idx, tick)
            self.assertIsNone(r.pending)
        updated = self.actions.copy()
        updated[:10] = self.actions[4:14]
        updated[10, 0] = 0.14
        status = dict(roundtrip_passed=True, hard_prefix_lock=True, locked_steps=10, inference_delay=10,
                      prefix_length=46, execution_horizon=4)
        self.infer.return_value = (dict(actions=updated, rtc_status=status), 1, 200)
        await r.step(4, self.state, {}, oldest_us=1)
        await r.pending.task
        req = self.infer.await_args.args[0]["rtc"]
        self.assertEqual((req["execution_horizon"], req["inference_delay"]), (4, 10))
        np.testing.assert_array_equal(req["previous_actions"], self.actions[4:])
        for row in range(1, 11):
            raw, cmd, chunk, idx, _ = await r.step(row + 4, self.state, {}, oldest_us=1)
            self.assertEqual((chunk, idx), (1, row))
            np.testing.assert_array_equal(raw, updated[row])
            self.assertIsNone(r.pending)
        self.assertLess(cmd[0], raw[0])  # the per-tick step limit still applies
        await r.step(15, self.state, {}, oldest_us=1)
        self.assertEqual(r.pending.dispatch_s, 11)
        self.assertIsNone(r.trajectory)

    async def test_trained_direct_rejects_expired_prefix_and_caps_delay(self):
        r = self.runner
        r.active_actions = np.tile(self.state, (50, 1))
        r.wall_delays.append(0.8)
        r.cursor = 4
        status = dict(roundtrip_passed=True, hard_prefix_lock=True, locked_steps=20, inference_delay=20,
                      prefix_length=46, execution_horizon=4)
        self.infer.return_value = (dict(actions=r.active_actions.copy(), rtc_status=status), 1, 700)
        r._maybe_dispatch_next(0, {}, False)
        await r.pending.task
        self.assertEqual(r.pending.delay, 20)
        r.cursor = 25
        self.assertEqual(r._poll_pending(21), (None, {}))
        self.assertEqual(self.log.event.call_args.kwargs["reason"], "trained_prefix_expired")

    async def test_direct_resumes_normal_rtc_after_tracking_hold(self):
        r = self.runner
        r.prev_cmd = self.state.copy()
        r.active_actions = self.actions.copy()
        r.cursor, r.direct_first_free = 15, 12
        lagged = self.state.copy()
        lagged[0] = 0.25
        self.assertEqual((await r.step(15, lagged, {}, oldest_us=1))[-1], "lag_hold")
        self.assertEqual(r.cursor, 15)
        self.assertIsNone(r.pending)
        self.assertIsNone((await r.step(16, self.state, {}, oldest_us=1))[-1])
        self.assertEqual(r.pending.dispatch_s, 15)
        self.assertEqual(r.cursor, 16)

    async def test_opening_both_grippers_keeps_inflight_trained_rtc_prefix(self):
        r = self.runner
        r.chunk_id = 0
        r.active_actions = self.actions.copy()
        r.active_actions[:5, [6, 13]] = 0.003
        r.prev_cmd = r.active_actions[0].copy()
        held = self.state.copy()
        held[[6, 13]] = [0.0278, 0.0762]
        reply = asyncio.get_running_loop().create_future()

        async def delayed_infer(_):
            return await reply

        self.infer.side_effect = delayed_infer
        # The first request goes out during contact. Both hands then open
        # before the reply arrives. Neither arm should pause or reset.
        for row in range(7):
            state = held if row < 6 else self.state
            _, cmd, chunk, index, reason = await r.step(30 + row, state, {}, oldest_us=1)
            if row == 4:
                await asyncio.sleep(0)
                self.infer.assert_awaited_once()
            self.assertEqual((chunk, index, reason), (0, row, None))
            np.testing.assert_array_equal(cmd, r.active_actions[row])
        self.assertEqual((r.pending.mode, r.pending.dispatch_s), ("rtc_v3", 4))
        d = r.pending.delay
        updated = self.actions.copy()
        updated[:d] = r.active_actions[4:4 + d]
        updated[d:, 13] = 0.003
        status = dict(roundtrip_passed=True, hard_prefix_lock=True, locked_steps=d, inference_delay=d,
                      prefix_length=46, execution_horizon=4)
        reply.set_result((dict(actions=updated, rtc_status=status), 1, 200))
        await r.pending.task
        for row in range(3, d + 1):
            raw, _, chunk, index, reason = await r.step(34 + row, self.state, {}, oldest_us=1)
            self.assertEqual((chunk, index, reason), (1, row, None))
            np.testing.assert_array_equal(raw, updated[row])
        self.infer.assert_awaited_once()
        self.assertIn("rtc", self.infer.await_args.args[0])
        self.assertIsNone(r.pending)


class AdaptiveTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.args = rtc.parse_args(compare.client_args(8, True, compare.LOGS, 180, adaptive=True))
        self.infer = AsyncMock()
        self.log = Mock()
        self.runner = rtc._RtcV3Runner(
            self.args, horizon=30, s_min=8, d_init=10, nominal_delay_steps=10, hard_prefix_lock=False,
            infer_chunk=self.infer, run_log=self.log, print_line=Mock(),
        )
        self.addAsyncCleanup(self.runner.close)
        self.state = np.zeros(14, dtype=np.float32)
        self.state[[6, 13]] = 0.097
        self.actions = np.tile(self.state, (30, 1))
        self.runner.prev_cmd = self.state.copy()
        self.runner.chunk_id = 145
        self.runner.active_actions = self.actions.copy()
        self.runner._install_trajectory(self.runner.active_actions, 0)

    async def test_trained_h50_profile_and_late_rejection(self):
        task = compare.load_task(compare.ROOT / "config/piper-pi05-book-cup-h50-trained-rtc.json")
        args = rtc.parse_args(compare.client_args(8, False, compare.LOGS, adaptive=True, task=task))
        self.assertTrue(args.training_rtc)
        self.assertEqual(args.action_horizon, 50)
        meta = dict(task, policy_hz=30, action_dim=14, action_horizon=50, action_space="delta",
                    camera_keys=list(rtc.CAMERA_OBS_KEYS.values()))
        trained = dict(mode="trained", prefix_conditioning="training-rtc-v1", hard_prefix_lock=True,
                       attention_schedule="none", guidance_extent="none", num_steps=5, max_delay=20,
                       locked_action_dims=14, horizon=50, supports_jpeg_images=True)
        rtc._check_task_profile(args, meta, trained)
        with self.assertRaises(RuntimeError):
            rtc._check_task_profile(args, meta, dict(trained, prefix_conditioning="soft-vjp-v1"))
        r = self.runner
        r.args, r.horizon, r.hard_prefix_lock = args, 50, True
        r.active_actions = np.tile(self.state, (50, 1))
        r.trajectory = rtc.Continuation(self.state, np.zeros(14), r.active_actions, intervals=np.full(50, 0.034))
        r.wall_delays.extend([0.8, 0.8])
        r.cursor, r.trajectory_elapsed = 8, 0.272
        reply = dict(trained, inference_delay=20, execution_horizon=8, prefix_length=42,
                     roundtrip_passed=True, locked_steps=20)
        self.infer.return_value = (dict(actions=r.active_actions.copy(), rtc_status=reply), 1, 700)
        r._maybe_dispatch_next(0, {}, False)
        await r.pending.task
        self.assertEqual(r.pending.delay, 20)
        r.cursor = 29
        self.assertEqual(r._poll_pending(21), (None, {}))
        self.assertEqual(self.log.event.call_args.kwargs["reason"], "trained_prefix_expired")

    def test_launcher_keeps_baseline_separate(self):
        self.assertTrue(self.args.rtc_adaptive and self.args.require_open_grippers)
        self.assertEqual(self.args.max_ticks, 5400)
        dry = rtc.parse_args(compare.client_args(8, False, compare.LOGS, adaptive=True))
        self.assertEqual(dry.max_ticks, 300)
        self.assertTrue(dry.rtc_adaptive)
        self.assertFalse(dry.execute or dry.open_grippers_on_start)
        self.assertFalse(rtc.parse_args(compare.client_args(8, True, compare.LOGS)).rtc_adaptive)
        self.assertEqual(self.args.rtc_retime_relaxation, 0.7)
        self.assertEqual(dry.rtc_retime_relaxation, 0.7)
        legacy = rtc.parse_args(compare.client_args(8, False, compare.LOGS, adaptive=True, legacy_timing=True))
        self.assertEqual(legacy.rtc_retime_relaxation, 1.0)
        self.assertTrue(legacy.rtc_adaptive)

    def test_task_override_reuses_timing_and_checks_server_contract(self):
        task = dict(policy_url="ws://mock", exp_name="new", checkpoint_step=3500, prompt="Test instruction")
        args = rtc.parse_args(compare.client_args(8, False, compare.LOGS, adaptive=True, task=task))
        self.assertEqual((args.policy_url, args.prompt, args.expected_exp_name, args.expected_checkpoint_step),
                         ("ws://mock", "Test instruction", "new", 3500))
        self.assertEqual((args.action_hz, args.action_horizon, args.execute_steps, args.rtc_retime_relaxation),
                         (30, 30, 8, 0.7))
        meta = dict(task, policy_hz=30, action_dim=14, action_horizon=30, action_space="delta",
                    camera_keys=list(rtc.CAMERA_OBS_KEYS.values()))
        guided = dict(prefix_conditioning="soft-vjp-v1", hard_prefix_lock=False, attention_schedule="exp",
                      guidance_extent="all_remaining", num_steps=5, supports_jpeg_images=True)
        rtc._check_task_profile(args, meta, guided)
        for key in ("exp_name", "prompt", "checkpoint_step", "action_horizon", "policy_hz", "action_dim", "camera_keys"):
            with self.subTest(key=key), self.assertRaisesRegex(RuntimeError, key):
                rtc._check_task_profile(args, {**meta, key: None}, guided)
        with self.assertRaisesRegex(RuntimeError, "num_steps"):
            rtc._check_task_profile(args, meta, dict(guided, num_steps=10))

    def test_smoothing_at_joint_limits_keeps_float32_waypoints_in_bounds(self):
        r = self.runner
        self.actions[:, 5] = r.high[5]
        self.actions[:, 12] = r.low[12]
        self.actions[:, 2] = r.low[2]
        original = self.actions.copy()
        r.trajectory = None
        r.prev_cmd = self.actions[0].copy()
        r._install_trajectory(self.actions, 0)
        np.testing.assert_array_equal(self.actions, original)
        np.testing.assert_array_equal(r.trajectory.actions, original)
        self.assertGreater(r.plan_ms, 0.0)

    def test_cached_frame_and_robot_both_count(self):
        stamps = dict.fromkeys(rtc.CAMERA_ORDER, 999_000)
        robot = SimpleNamespace(obs_ts_us=998_000)
        with patch.object(rtc.time, "time_ns", return_value=1_000_000_000):
            self.assertEqual(rtc._oldest_input_us(stamps, {"arm": robot}), 998_000)
            stamps["wrist_left"] = 997_000
            self.assertEqual(rtc._oldest_input_us(stamps, {"arm": robot}), 997_000)
            for stamp in (None, 600_000, 1_000_001):
                stamps["wrist_left"] = stamp
                with self.assertRaisesRegex(RuntimeError, "timestamps"):
                    rtc._oldest_input_us(stamps, {"arm": robot})

    async def test_adaptive_dispatch_enforces_s_min_and_combines_budget_with_ceiling_projection(self):
        r = self.runner
        r.trajectory = rtc.Continuation(self.state, np.zeros(14), self.actions, intervals=np.full(30, 0.10))
        r.wall_delays.extend([0.28, 0.30])
        r.budget = rtc.LatencyBudget(6, size=10)
        r.last_request = rtc.time.monotonic() - 1.0
        # Never dispatch before s_min, even if last_request was long ago.
        r.cursor, r.trajectory_elapsed = 4, 0.4
        r._maybe_dispatch_next(0, {}, False)
        self.assertIsNone(r.pending)
        # Never dispatch while lag_holding or on a locked prefix node.
        r.cursor, r.trajectory_elapsed = 8, 0.8
        r.lag_holding = True
        r._maybe_dispatch_next(1, {}, False)
        self.assertIsNone(r.pending)
        r.lag_holding = False
        r.trajectory.locked_steps = 8
        r._maybe_dispatch_next(2, {}, False)
        self.assertIsNone(r.pending)
        # At cursor=8 on 0.10s intervals, d_proj=4 (ceiling +1 over 3); budget=6 wins.
        r.trajectory.locked_steps = 0
        r._maybe_dispatch_next(3, {}, False)
        r._maybe_dispatch_next(4, {}, False)
        await r.pending.task
        self.infer.assert_awaited_once()
        req = self.infer.await_args.args[0]["rtc"]
        self.assertEqual((req["execution_horizon"], req["inference_delay"]), (8, 6))
        self.assertEqual(req["previous_actions"].shape, (22, 14))

        # Outlier budget=14 is capped at max(s_min=8, d_proj+3=7) -> 8.
        r.pending = None
        r.chunk_dispatched = False
        r.budget = rtc.LatencyBudget(14, size=10)
        r._maybe_dispatch_next(5, {}, False)
        await r.pending.task
        self.assertEqual(self.infer.await_args.args[0]["rtc"]["inference_delay"], 8)

        # On a fast 0.033s trajectory, ceiling projection d_proj=11 beats low budget=2.
        r.pending = None
        r.chunk_dispatched = False
        r.budget = rtc.LatencyBudget(2, size=10)
        r.trajectory = rtc.Continuation(self.state, np.zeros(14), self.actions, intervals=np.full(30, 0.033))
        r.cursor, r.trajectory_elapsed = 8, 8 * 0.033
        r._maybe_dispatch_next(6, {}, False)
        await r.pending.task
        self.assertEqual(self.infer.await_args.args[0]["rtc"]["inference_delay"], 11)

    async def test_opening_after_contact_does_not_interrupt_c2_or_trigger_an_extra_request(self):
        r = self.runner
        r.active_actions[:5, 13] = 0.003
        r.prev_cmd = r.active_actions[0].copy()
        r.trajectory = None
        r._install_trajectory(r.active_actions, 0)
        plan = r.trajectory
        state = self.state.copy()
        state[13] = 0.0762
        opened = False
        for tick in range(90):
            opened |= state[13] >= 0.09
            _, cmd, chunk, _, reason = await r.step(tick, state, {"frame": tick}, oldest_us=1)
            self.assertEqual((chunk, reason), (145, None))
            self.assertIs(r.trajectory, plan)
            state[13] = max(0.0762, cmd[13])
            if r.pending is not None:
                break
        self.assertTrue(opened)
        self.assertEqual((r.pending.mode, r.pending.dispatch_s), ("rtc_v3", 8))
        await r.pending.task
        self.infer.assert_awaited_once()
        req = self.infer.await_args.args[0]["rtc"]
        np.testing.assert_array_equal(req["previous_actions"], r.active_actions[8:])

    def test_bounded_smoothing_keeps_endpoints_and_grippers(self):
        actions = self.actions.copy()
        actions[3, 0] = 0.025
        actions[4, 6] = 0.095
        orig = actions.copy()
        self.runner.trajectory = None
        self.runner._install_trajectory(actions, 0)
        np.testing.assert_array_equal(actions, orig)
        self.assertAlmostEqual(self.runner.trajectory.actions[3, 0], 0.020)
        np.testing.assert_array_equal(self.runner.trajectory.actions[:, [6, 13]], orig[:, [6, 13]])
        np.testing.assert_array_equal(self.runner.trajectory.actions[[0, -1]], orig[[0, -1]])

    async def test_stale_rtc_reply_is_rejected_without_crashing(self):
        r = self.runner
        stale = asyncio.get_running_loop().create_future()
        stale.set_result(({"actions": self.actions}, 5, 950))
        r.pending = rtc.PendingChunk(
            stale, "rtc_v3", 0, 8, 6, self.actions[8:].copy(), sent_at=rtc.time.monotonic() - 1.0,
        )
        res, info = r._poll_pending(10)
        self.assertIsNone(res)
        self.assertEqual(info, {})
        self.assertIsNone(r.pending)
        rejected = [c.kwargs for c in self.log.event.call_args_list if c.args and c.args[0] == "rtc_rejected"]
        self.assertEqual(len(rejected), 1)
        self.assertIn("stale_reply", rejected[0]["reason"])

    async def test_adaptive_preserves_delayed_gripper_release_wave(self):
        from scripts import piper_rtc_core as core

        low, high = core.default_piper_bounds()
        state_pose = np.array(
            [-0.45, 2.53, -1.70, -0.59, -1.17, 0.40, 0.0277,
             0.0, 0.0005, -0.0005, 0.0, 0.051, 0.0, 0.0998],
            dtype=np.float32,
        )
        target_pose = state_pose.copy()
        target_pose[3] = -0.68
        target_pose[6] = 0.0002
        rng = np.random.default_rng(42)
        clock = [0.0]

        def predict_chunk(wire_obs):
            horizon = 30
            unguided = np.tile(target_pose.astype(np.float64), (horizon, 1))
            t = np.linspace(0.0, 1.0, horizon)
            unguided[:, 3] = state_pose[3] * (1.0 - 0.85 * t) + target_pose[3] * (0.85 * t)
            unguided[:, :6] += rng.normal(0.0, 0.025, size=(1, 6))
            unguided[:, list(core.PIPER_ARM_INDICES)] += rng.normal(0.0, 0.003, size=(horizon, 12))
            for k in range(14, horizon):
                frac = min(1.0, (k - 14 + 1) / 6.0)
                unguided[k, 6] = 0.0002 + frac * (0.0998 - 0.0002)
            req = wire_obs.get("rtc")
            if req is None:
                return np.clip(unguided, low, high).astype(np.float32)
            old_suffix = np.asarray(req["previous_actions"], dtype=np.float64)
            d = int(req["inference_delay"])
            w = core.compute_prefix_weights(d, len(old_suffix), horizon, "exp")[:len(old_suffix), None] * 0.70
            out = unguided.copy()
            out[:len(old_suffix)] = w * old_suffix + (1.0 - w) * unguided[:len(old_suffix)]
            out = np.clip(out, low, high).astype(np.float32)
            return out

        inflight: list[tuple[float, asyncio.Future, dict]] = []

        async def mock_infer(wire_obs):
            req = wire_obs.get("rtc")
            actions = predict_chunk(wire_obs)
            if req is None:
                return {"actions": actions}, 5.0, 250.0
            fut = asyncio.get_running_loop().create_future()
            inflight.append((clock[0] + 0.30, fut, {
                "actions": actions,
                "rtc_status": {
                    "roundtrip_passed": True,
                    "hard_prefix_lock": False,
                    "locked_steps": 0,
                    "inference_delay": int(req["inference_delay"]),
                    "execution_horizon": int(req["execution_horizon"]),
                    "prefix_length": len(req["previous_actions"]),
                },
                "server_timing": {"infer_ms": 260.0},
            }))
            return await fut

        args = rtc.parse_args(compare.client_args(8, False, compare.LOGS, 180, adaptive=True))
        runner = rtc._RtcV3Runner(
            args, horizon=30, s_min=8, d_init=6, nominal_delay_steps=6, hard_prefix_lock=False,
            infer_chunk=mock_infer, run_log=Mock(), print_line=Mock(),
        )
        self.addAsyncCleanup(runner.close)
        runner.prev_cmd = target_pose.copy()
        runner.active_actions = np.tile(target_pose, (30, 1))
        runner.chunk_id = 0
        runner._install_trajectory(runner.active_actions, 0)

        opened_at_chunk = None
        max_g_m = 0.0
        # Keep asyncio's own monotonic clock independent of the simulated tick.
        with patch.object(rtc, "time", Mock(wraps=rtc.time, monotonic=lambda: clock[0])):
            for tick in range(180):
                clock[0] = tick / 30.0
                for ready_at, fut, payload in list(inflight):
                    if clock[0] >= ready_at - 1e-9 and not fut.done():
                        fut.set_result((payload, 5.0, 295.0))
                        inflight.remove((ready_at, fut, payload))
                await asyncio.sleep(0)
                _, cmd, chunk_id, _, _ = await runner.step(tick, state_pose, {})
                max_g_m = max(max_g_m, float(cmd[6]))
                if float(cmd[6]) >= 0.04:
                    opened_at_chunk = chunk_id
                    break
        self.assertIsNotNone(opened_at_chunk, f"gripper never opened; max_g={max_g_m * 1000:.1f}mm")
        self.assertLessEqual(opened_at_chunk, 5)

    def test_fast_c2_speeds_up_arm_and_gripper_while_keeping_c2_continuity_and_bounds(self):
        from scripts import piper_rtc_core as core

        # 50-step chunk with arm accel kink, micro-noise spike, and gripper closing ramp.
        t = np.linspace(0.0, 1.0, 50)
        actions = np.tile(self.state, (50, 1))
        actions[:, 0] = 0.25 * np.sin(2.5 * np.pi * t)
        actions[10, 0] += 0.025  # sharp spike capped by smooth_max_rad
        actions[15:25, 6] = np.linspace(0.097, 0.010, 10)
        actions[25:, 6] = 0.010
        actions[:, 1] = np.clip(0.005 * ((-1) ** np.arange(50)), 0.0, None)
        orig = actions.copy()

        base_args = rtc.parse_args(compare.client_args(8, False, compare.LOGS, adaptive=True))
        fast_args = rtc.parse_args(compare.client_args(8, False, compare.LOGS, fast_c2=True))
        plans = []
        for args in (base_args, fast_args):
            runner = rtc._RtcV3Runner(
                args, horizon=50, s_min=8, d_init=6, nominal_delay_steps=6, hard_prefix_lock=False,
                infer_chunk=self.infer, run_log=Mock(), print_line=Mock(),
            )
            runner.prev_cmd = actions[0].copy()
            runner._install_trajectory(actions.copy(), 0)
            plans.append((runner, runner.trajectory))

        (base_runner, base_plan), (fast_runner, fast_plan) = plans
        self.assertLess(fast_plan.duration, base_plan.duration)
        self.assertLess(fast_plan.scale, base_plan.scale)
        # Endpoints and grippers remain untouched; bounds stay satisfied.
        np.testing.assert_array_equal(fast_plan.actions[[0, -1]], orig[[0, -1]])
        np.testing.assert_array_equal(fast_plan.actions[:, [6, 13]], orig[:, [6, 13]])
        self.assertGreaterEqual(fast_plan.actions[:, 0].min(), fast_runner.low[0] - 1e-7)
        self.assertLessEqual(fast_plan.actions[:, 0].max(), fast_runner.high[0] + 1e-7)
        self.assertGreaterEqual(fast_plan.actions[:, 6].min(), 0.0)
        self.assertLessEqual(fast_plan.actions[:, 6].max(), fast_runner.gripper_max_m)
        # Five-point smoothing cap allows adjusting a 0.025 rad spike by at most 0.015 rad.
        spike_runner = rtc._RtcV3Runner(
            fast_args, horizon=50, s_min=8, d_init=6, nominal_delay_steps=6, hard_prefix_lock=False,
            infer_chunk=self.infer, run_log=Mock(), print_line=Mock(),
        )
        spike = np.tile(self.state, (30, 1))
        spike[3, 0] = 0.025
        spike_runner.prev_cmd = spike[0].copy()
        spike_runner._install_trajectory(spike.copy(), 0)
        self.assertAlmostEqual(spike_runner.trajectory.actions[3, 0], 0.010, places=5)
        # CommittedContinuation preserves C2 continuity at 0 and locked_duration.
        fast_runner.trajectory_elapsed = 0.15
        used = core.consumed_actions(fast_plan, 0.15) - 1
        v0, a0 = core.reference_derivatives(fast_plan, 0.15)
        p0 = fast_plan.sample(0.15)
        next_actions = np.vstack([actions[8:], np.repeat(actions[-1:], 8, axis=0)])
        fast_runner._install_trajectory(next_actions, used, locked_steps=4, old_request_index=1)
        handoff = fast_runner.trajectory
        np.testing.assert_allclose(handoff.sample(0.0), p0, atol=1e-7)
        np.testing.assert_allclose(handoff.derivatives(0.0)[0], v0, atol=1e-7)
        np.testing.assert_allclose(handoff.derivatives(0.0)[1], a0, atol=1e-7)
        b_time = handoff.locked_duration
        pb = fast_plan.sample(0.15 + b_time)
        vb, ab = core.reference_derivatives(fast_plan, 0.15 + b_time)
        np.testing.assert_allclose(handoff.sample(b_time), pb, atol=1e-7)
        np.testing.assert_allclose(handoff.derivatives(b_time)[0], vb, atol=1e-7)
        np.testing.assert_allclose(handoff.derivatives(b_time)[1], ab, atol=1e-6)
        self.assertEqual(handoff.gripper_acceleration, 3.5)
