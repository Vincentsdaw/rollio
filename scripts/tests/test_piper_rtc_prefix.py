"""Device-clock prefix tests. No PiPER, IPC services or policy server needed."""

import asyncio
import io
import json
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

import numpy as np

from scripts import compare_piper_pi05_rtc as launch
from scripts import run_piper_pi05_rtc_client as rtc

ARMS = list(rtc.ARM_INDICES)
GRIPS = list(rtc.GRIPPER_INDICES)


def options(*, trained=False, direct=False, live=False, steps=8):
    preset = "trained-rtc" if trained else "aligned"
    task = launch.load_task(launch.ROOT / f"config/piper-pi05-book-cup-h50-{preset}.json")
    return rtc.parse_args(
        launch.client_args(
            steps,
            live,
            launch.LOGS,
            task=task,
            align_prefix=True,
            direct=direct,
            fast_c2=not direct,
        )
    )


def response(request, *, trained, update=None):
    d = request["inference_delay"]
    old = request["previous_actions"]
    actions = np.vstack([old, np.repeat(old[-1:], request["execution_horizon"], axis=0)])
    if update is not None:
        update(actions, d)
    status = dict(
        roundtrip_passed=True,
        hard_prefix_lock=trained,
        locked_steps=d if trained else 0,
        execution_horizon=request["execution_horizon"],
        prefix_length=len(old),
        inference_delay=d,
        prefix_conditioning="training-rtc-v1" if trained else "soft-vjp-v1",
    )
    return dict(actions=actions, rtc_status=status), 4.0, 270.0


class PrefixTests(unittest.TestCase):
    def test_estimates_sent_command_lag_not_encoder_lag(self):
        hist = rtc.ArmCommandHistory(c2=True)
        low, high = rtc.default_piper_bounds()
        actions = np.zeros((60, 14), dtype=np.float32)
        actions[:, 0] = np.arange(60) * 0.012
        actions[:, 7] = -actions[:, 0]
        actions[:, 6] = 0.09
        for tick in range(40):
            hist.observe(actions[max(tick - 5, 0), ARMS])
            if tick in (20, 32):
                source = actions[tick : tick + 16]
                p = hist.forecast(source, source, 7, low, high)
                self.assertEqual(p.lead, 4 if tick == 20 else 5)
                np.testing.assert_allclose(p.wire[0, ARMS], hist.sent)
                np.testing.assert_array_equal(p.wire[:, GRIPS], source[:, GRIPS])
                np.testing.assert_array_equal(p.wire[p.lead :, ARMS], source[: -p.lead, ARMS])
            hist.record(actions[tick])
        np.testing.assert_allclose(p.wire[:, 0], actions[27:43, 0])
        self.assertEqual(hist.forecast(source, source, 1, low, high).lead, 1)
        self.assertEqual(hist.lead, 5)

    def test_driver_streams_use_latest_values_and_fail_closed(self):
        def sample(ts, value, count=6):
            payload = SimpleNamespace(timestamp_us=ts, values=[value] * 6, len=count)
            return SimpleNamespace(payload=lambda: SimpleNamespace(contents=payload))

        tap = rtc.SentArmTargets.__new__(rtc.SentArmTargets)
        for stamp, value, count in [
            (999_000, 0.2, 6),
            (900_000, 0.2, 6),
            (1_000_001, 0.2, 6),
            (999_000, np.nan, 6),
            (999_000, 0, 5),
            (989_000, 0, 6),
        ]:
            tap.latest = [None, None]
            a, b = Mock(), Mock()
            a.receive.side_effect = [
                sample(990_000, 0),
                sample(stamp, value, count),
                None,
                None,
                None,
            ]
            b.receive.side_effect = [sample(999_000, -0.4), None, None, None]
            tap.subscribers = [a, b]
            with (
                self.subTest(stamp=stamp, value=value, count=count),
                patch("time.time_ns", return_value=1_000_000_000),
            ):
                if value == 0.2 and stamp == 999_000:
                    joints, stamps = tap.read()
                    np.testing.assert_allclose(joints, [0.2] * 6 + [-0.4] * 6)
                    self.assertEqual(stamps, [999_000, 999_000])
                    np.testing.assert_array_equal(tap.read()[0], joints)
                    with (
                        patch("time.time_ns", return_value=1_100_000_000),
                        self.assertRaises(RuntimeError),
                    ):
                        tap.read()
                else:
                    with self.assertRaises(RuntimeError):
                        tap.read()

    def test_launcher_is_opt_in_and_keeps_safety_gates(self):
        with (
            TemporaryDirectory() as tmp,
            patch.object(launch, "LOGS", Path(tmp)),
            patch("builtins.print"),
            patch("builtins.input") as confirm,
            patch.object(launch.os, "execvp") as start,
        ):
            config = launch.ROOT / "config/piper-pi05-book-cup-h50-aligned.json"
            for flag in (["--fast-c2"], ["--direct"], []):
                confirm.return_value = "LIVE 8"
                args = [
                    "compare",
                    "live",
                    "8",
                    "--align-prefix",
                    "--task-config",
                    str(config),
                    *flag,
                ]
                with patch.object(sys, "argv", args):
                    launch.main()
                command = start.call_args.args[1]
                parsed = rtc.parse_args(command[command.index(str(launch.CLIENT)) + 1 :])
                self.assertTrue(parsed.rtc_adaptive and parsed.rtc_align_prefix)
                self.assertTrue(parsed.log_dir.name.endswith("_aligned"))
                self.assertTrue(parsed.require_open_grippers and parsed.execute)
                self.assertEqual(parsed.max_ticks, 2700)
                self.assertEqual(parsed.tracking_lag_hold_rad, 0.20)
                self.assertEqual(parsed.max_joint_step_rad, 0.045)
                self.assertTrue(confirm.called)
            confirm.reset_mock()
            for bad in ("--legacy-timing", "--sync", "--sync-retry"):
                with (
                    patch("sys.argv", ["compare", "live", "8", "--align-prefix", bad]),
                    patch("sys.stderr"),
                    self.assertRaises(SystemExit),
                ):
                    launch.main()
                confirm.assert_not_called()
        for bad in (
            [],
            ["--rtc-adaptive", "--action-hz", "20"],
            ["--rtc-adaptive", "--probe-server"],
            ["--rtc-adaptive", "--execute", "--rollio-url", "ws://remote"],
        ):
            with patch("sys.stderr"), self.assertRaises(SystemExit):
                rtc.parse_args(["--rtc-align-prefix", *bad])
        self.assertFalse(rtc.parse_args([]).rtc_align_prefix)
        local = rtc.parse_args(
            [
                "--rtc-align-prefix",
                "--rtc-adaptive",
                "--execute",
                "--rollio-url",
                "ws://localhost:9200",
            ]
        )
        self.assertTrue(local.rtc_align_prefix)

    def test_summary_isolates_aligned_logs(self):
        with (
            TemporaryDirectory() as tmp,
            patch.object(launch, "LOGS", Path(tmp)),
            patch.object(launch, "summarize") as show,
        ):
            for folder in ("s8_direct_aligned", "s8_adaptive_fast", "s8_adaptive_fast_aligned"):
                group = Path(tmp) / folder
                group.mkdir()
                (group / "run_1.jsonl").touch()
            for flags, folder in [
                ([], "s8_adaptive_fast"),
                (["--align-prefix"], "s8_adaptive_fast_aligned"),
            ]:
                with patch("sys.argv", ["compare", "summary", "8", "--fast-c2", *flags]):
                    launch.main()
                show.assert_called_once_with(Path(tmp) / folder / "run_1.jsonl")
                show.reset_mock()


class HandoffTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.state = np.zeros(14, dtype=np.float32)
        self.state[GRIPS] = 0.09
        self.actions = np.tile(self.state, (50, 1))
        self.actions[:, 0] = np.arange(50) * 0.006
        self.actions[:, 7] = -self.actions[:, 0]
        self.actions[:, 6] -= np.arange(50) * 0.0005
        self.log = rtc.LiveRunLog(events_file=io.StringIO())

    def make_runner(self, **params):
        args = options(**params)
        self.infer = AsyncMock(return_value=({"actions": self.actions}, 1, 210))
        runner = rtc._RtcV3Runner(
            args,
            horizon=50,
            s_min=args.execute_steps,
            d_init=8,
            nominal_delay_steps=8,
            hard_prefix_lock=args.training_rtc,
            infer_chunk=self.infer,
            run_log=self.log,
            print_line=Mock(),
        )
        runner.wall_delays.append(0.28)
        self.addAsyncCleanup(runner.close)
        return runner

    async def test_direct_early_reply_preserves_exact_commands_and_gripper_order(self):
        for trained in (True, False):
            r = self.make_runner(trained=trained, direct=True, live=True)
            state = self.state.copy()
            old_steps = []
            for tick in range(8):
                _, cmd, *_ = await r.step(tick, state, {}, oldest_us=1, sent_arms=state[ARMS])
                old_steps.append(cmd.copy())
                state = cmd
            self.assertIsNone(r.pending)

            def update(actions, delay, trained=trained):
                if not trained:
                    actions[:delay, 0] += 0.01
                    actions[:delay, 6] = 0.01
                actions[delay:, 0] = 0.18
                actions[delay:, 6] = 0.05

            async def reply(obs, trained=trained, update=update):
                return response(obs["rtc"], trained=trained, update=update)

            self.infer.side_effect = reply
            prev = state.copy()
            history = self.actions.copy()
            first = await r.step(8, state, {}, oldest_us=1, sent_arms=old_steps[3][ARMS])
            pending = r.pending
            await pending.task
            req = self.infer.await_args.args[0]["rtc"]
            self.assertEqual((req["execution_horizon"], req["inference_delay"]), (8, 15))
            wire = req["previous_actions"]
            np.testing.assert_array_equal(wire[:5, ARMS], np.asarray(old_steps)[-5:, ARMS])
            np.testing.assert_array_equal(wire[7:, GRIPS], history[15:, GRIPS])
            for k in range(10):
                expected = rtc._apply_safety_filter(history[k + 8], prev, 8 + k, 15, 0.045)
                result = (
                    first
                    if k == 0
                    else await r.step(8 + k, prev, {}, oldest_us=1, sent_arms=prev[ARMS])
                )
                np.testing.assert_allclose(result[1], expected, atol=1e-7)
                np.testing.assert_allclose(wire[k + 5, ARMS], expected[ARMS], atol=1e-7)
                np.testing.assert_allclose(wire[k, GRIPS], expected[GRIPS], atol=1e-7)
                prev = expected
            np.testing.assert_array_equal(self.actions, history)
            out = await r.step(18, prev, {}, oldest_us=1, sent_arms=prev[ARMS])
            self.assertEqual(out[3], 10)
            self.assertAlmostEqual(out[0][0], 0.18)
            self.assertAlmostEqual(out[1][0], prev[0] + 0.045)
            self.assertAlmostEqual(out[1][6], history[18, 6])
            self.assertAlmostEqual(r.active_actions[15, 6], 0.05)
            self.assertAlmostEqual(r.active_actions[-1, 0], 0.18)

    async def test_c2_resamples_slow_curve_and_hands_off_on_the_control_clock(self):
        r = self.make_runner(trained=True)
        old = rtc.Continuation(self.state, np.zeros(14), self.actions, intervals=np.full(50, 0.105))
        r.active_actions = self.actions.copy()
        r.trajectory = old
        r.trajectory_elapsed = elapsed = old.times[8] + 0.02
        r.chunk_id = 0
        r.cursor = 8
        r.prev_cmd = old.sample(elapsed - 1 / 30).astype(np.float32)
        for j in range(5, 0, -1):
            r.history.record(old.sample(elapsed - j / 30))
        future = asyncio.get_running_loop().create_future()

        async def predict(obs):
            return await future

        self.infer.side_effect = predict
        for j in range(7):
            _, cmd, *_ = await r.step(j + 32, self.state, {})
            np.testing.assert_allclose(cmd, old.sample(elapsed + j / 30), atol=1e-7)
        await asyncio.sleep(0)
        req = self.infer.await_args.args[0]["rtc"]
        self.assertEqual(req["inference_delay"], 13)
        self.assertEqual(req["execution_horizon"], 8)
        wire = req["previous_actions"]
        self.assertEqual(wire.shape, (42, 14))
        self.assertLess(r.cursor - 8, 4)
        for j in range(42):
            np.testing.assert_allclose(
                wire[j, ARMS], old.sample(elapsed + (j - 3) / 30)[ARMS], atol=1e-7
            )
            np.testing.assert_allclose(
                wire[j, GRIPS], old.sample(elapsed + j / 30)[GRIPS], atol=1e-7
            )
        future.set_result(response(req, trained=True))
        await r.pending.task
        for j in range(7, 10):
            _, cmd, chunk, *_ = await r.step(j + 32, self.state, {})
            self.assertEqual(chunk, 1)
            np.testing.assert_allclose(cmd, old.sample(elapsed + j / 30), atol=1e-7)
        plan = r.trajectory
        self.assertEqual(plan.locked_steps, 2)
        self.assertAlmostEqual(plan.locked_duration, 2 / 30)
        for der in (0, 1):
            np.testing.assert_allclose(
                plan.derivatives(plan.locked_duration)[der],
                old.derivatives(elapsed + 9 / 30)[der],
                atol=1e-7,
            )
        np.testing.assert_allclose(plan.tail.actions[0, ARMS], wire[13, ARMS], atol=1e-7)
        self.assertAlmostEqual(plan.tail.actions[0, 6], wire[10, 6])
        events = [json.loads(s) for s in self.log.events_file.getvalue().splitlines()]
        c = events[-1]
        self.assertEqual((c["actual_r"], c["arm_lead_ticks"], c["first_free_idx"]), (7, 3, 10))
        self.assertEqual(c["old_knots_used"], 2)

    async def test_repeated_c2_handoffs_keep_progress_and_release_at_two_latencies(self):
        # A moving arm plus a smooth release spanning multiple replans. Simulate
        # the router sending arm commands three periods after they were issued.
        for trained in (False, True):
            for wait in (9, 16):
                with self.subTest(trained=trained, wait=wait):
                    await self.simulate_release(trained, wait)

    async def simulate_release(self, trained, wait):
        def plan(tick):
            t = np.arange(tick, tick + 50)
            actions = np.tile(self.state, (50, 1))
            actions[:, 0] = 0.002 * np.maximum(0, t - 3)
            phase = np.clip((t - 35) / 18, 0, 1)
            actions[:, 6] = 0.05 - 0.04 * np.cos(np.pi * phase)
            return actions

        r = self.make_runner(live=True, trained=trained)
        r.wall_delays.clear()
        r.wall_delays.append(wait / 30)
        log = r.run_log = rtc.LiveRunLog(events_file=io.StringIO())
        clock = [0.0]
        queue = []

        async def server(obs):
            t = obs["tick"]
            if "rtc" not in obs:
                return {"actions": plan(t)}, 1.0, 200.0

            def predict(actions, d):
                actions[d:] = plan(t)[d:]

            fut = asyncio.get_running_loop().create_future()
            queue.append((t + wait, fut, response(obs["rtc"], trained=trained, update=predict)))
            return await fut

        self.infer.side_effect = server
        commands = [plan(0)[0]] * 3
        with patch.object(rtc, "time", Mock(wraps=rtc.time, monotonic=lambda: clock[0])):
            for tick in range(150):
                clock[0] = tick / 30
                if queue and queue[0][0] == tick:
                    _, future, answer = queue.pop()
                    future.set_result(answer)
                    await r.pending.task
                sent = commands[-3]
                _, cmd, _, _, hold = await r.step(
                    tick, sent, {"tick": tick}, oldest_us=1, sent_arms=sent[ARMS]
                )
                self.assertIsNone(hold)
                commands.append(cmd)
                await asyncio.sleep(0)
        events = [json.loads(line) for line in log.events_file.getvalue().splitlines()]
        accepted = [e for e in events if e["event"] == "chunk" and e["mode"] == "rtc_v3"]
        self.assertGreaterEqual(len(accepted), 5)
        self.assertFalse(any(e["event"] == "rtc_rejected" for e in events))
        self.assertTrue(all(e["actual_r"] == wait for e in accepted))
        # The trained 20-frame limit leaves two frames after 16 + 2.
        # The remaining one-frame error must match the synthetic arm speed.
        lead = min(3, 20 - wait - 2) if trained else 3
        for event in accepted:
            self.assertEqual(event["arm_lead_ticks"], lead)
            self.assertEqual(event["d"], wait + 2 + lead)
            self.assertAlmostEqual(
                event["prefix_sent_err_deg"], np.rad2deg(0.002 * (3 - lead)), delta=0.001
            )
        out = np.asarray(commands[3:])
        self.assertGreater(out[-1, 0], 0.28)
        self.assertGreater(out[65, 6], 0.085)
        self.assertLess(np.abs(np.diff(out[:, 6])).max(), 0.45 / 30 + 1e-6)

    async def test_interrupted_request_is_discarded_and_refreshed_after_hold(self):
        r = self.make_runner(direct=True, live=True)
        r.active_actions = self.actions.copy()
        r.cursor = 8
        r.chunk_id = 0
        r.prev_cmd = self.state.copy()
        self.infer.side_effect = lambda obs: response(obs["rtc"], trained=False)
        await r.step(0, self.state, {}, oldest_us=1, sent_arms=self.state[ARMS])
        await r.pending.task
        off = self.state.copy()
        off[0] = 0.4
        hold = await r.step(1, off, {}, oldest_us=1, sent_arms=self.state[ARMS])
        self.assertEqual(hold[-1], "lag_hold")
        self.assertEqual((r.cursor, r.chunk_id), (9, 0))
        self.assertIsNone(r.pending)
        await r.step(2, self.state, {}, oldest_us=1, sent_arms=self.state[ARMS])
        self.assertEqual(r.pending.dispatch_tick, 2)
        self.assertIn("prefix_interrupted_by_hold", self.log.events_file.getvalue())
        await r.pending.task
        r.pending.sent_at -= 1.0
        await r.step(3, off, {}, oldest_us=1, sent_arms=self.state[ARMS])
        self.assertIn("stale_reply", self.log.events_file.getvalue())
        self.assertIsNone(r.pending)
        await r.step(4, self.state, {}, oldest_us=1, sent_arms=self.state[ARMS])
        self.assertEqual(r.pending.dispatch_tick, 4)

    async def test_trained_delay_cap_and_expired_prefix(self):
        r = self.make_runner(direct=True, trained=True)
        r.wall_delays.clear()
        r.wall_delays.append(0.55)
        r.active_actions = self.actions.copy()
        r.prev_cmd = self.state.copy()
        r.cursor = 8
        for cmd in self.actions[:8]:
            r.history.record(cmd)
        self.infer.side_effect = lambda obs: response(obs["rtc"], trained=True)
        r._maybe_dispatch_next(0, {}, False)
        self.assertEqual((r.pending.delay, r.pending.execution_prefix.lead), (20, 2))
        await r.pending.task
        self.assertEqual(r._poll_pending(19), (None, {}))
        self.assertIn("trained_prefix_expired", self.log.events_file.getvalue())

    async def test_hard_prefix_drift_and_first_free_disagreement_are_checked(self):
        for drift in (True, False):
            r = self.make_runner(direct=True, trained=True)
            r.active_actions = self.actions.copy()
            r.prev_cmd = self.state.copy()
            r.cursor = 8
            for cmd in self.actions[:8]:
                r.history.record(cmd)

            def change(actions, d, drift=drift):
                actions[0 if drift else d, 0] += 0.30

            self.infer.side_effect = lambda obs, change=change: response(
                obs["rtc"], trained=True, update=change
            )
            r._maybe_dispatch_next(0, {}, False)
            await r.pending.task
            if drift:
                with self.assertRaisesRegex(RuntimeError, "prefix drifted"):
                    r._poll_pending(7)
            else:
                self.assertEqual(r._poll_pending(7), (None, {}))
                self.assertIn("overlap arm axis", self.log.events_file.getvalue())
            np.testing.assert_equal(r.active_actions, self.actions)

    async def test_live_requires_both_sent_streams_before_inference(self):
        r = self.make_runner(live=True)
        for sent in (None, np.zeros(6), np.full(12, np.nan)):
            with self.assertRaisesRegex(RuntimeError, "sent targets"):
                await r.step(0, self.state, {}, oldest_us=1, sent_arms=sent)
        self.infer.assert_not_awaited()
