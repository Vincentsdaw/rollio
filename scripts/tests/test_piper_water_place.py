"""Water-cycle intervention tests. No websocket, Rollio, or CAN access."""

import asyncio
import importlib.util
import io
import json
import sys
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

import numpy as np

from scripts import compare_piper_pi05_rtc as compare
from scripts import run_piper_pi05_rtc_client as rtc
from scripts.tests.test_run_piper_pi05_rtc_client import rtc_reply

TASK_FILE = compare.ROOT / "config/piper-pi05-ww-water-h50-trimmed.json"
TASK = compare.load_task(TASK_FILE)
HOME = np.zeros(14, dtype=np.float32)
HOME[[6, 13]] = .1


def arguments(**flags):
    return rtc.parse_args(compare.client_args(8, True, compare.LOGS, adaptive=True, task=TASK, **flags))


def runner(infer, **flags):
    return rtc._RtcV3Runner(
        arguments(**flags), horizon=50, s_min=8, d_init=10, nominal_delay_steps=10,
        hard_prefix_lock=False, infer_chunk=AsyncMock(side_effect=infer), run_log=Mock(), print_line=Mock(),
    )


class OptInTests(unittest.TestCase):
    def test_only_live_water_s8_adaptive_standard_c2(self):
        self.assertFalse(arguments().water_place_xy)
        self.assertFalse(arguments().water_start_retry)
        for flag in ("water_place_xy", "water_start_retry"):
            for options in ({"task": compare.load_task(compare.DEFAULT_TASK)}, {"execute": False},
                            {"steps": 4}, {"adaptive": False}, {"sync": True}, {"direct": True},
                            {"legacy_timing": True}, {"align_prefix": True}, {"fast_c2": True}):
                opts = dict(steps=8, execute=True, directory=compare.LOGS, task=TASK, adaptive=True)
                opts.update(options)
                with self.subTest(flag=flag, options=options), self.assertRaises(ValueError):
                    compare.client_args(**opts, **{flag: True})
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                rtc.parse_args(["--" + flag.replace("_", "-")])

    def test_driver_env_is_only_selected_after_confirmation_and_only_for_xy(self):
        for xy in (True, False):
            argv = ["compare", "live", "8", "--adaptive", "--task-config", str(TASK_FILE),
                    "--water-start-retry"] + (["--water-place-xy"] if xy else [])
            with (TemporaryDirectory() as d, patch.object(compare, "LOGS", Path(d)),
                  patch.object(sys, "argv", argv), patch("builtins.input", side_effect=["no", "LIVE 8"]),
                  patch.object(compare.os, "execvp") as launch, redirect_stdout(io.StringIO())):
                self.assertEqual(compare.main(), 1)
                launch.assert_not_called()
                compare.main()
                cmd = launch.call_args.args[1]
                self.assertEqual("--water-place-xy" in cmd, xy)
                self.assertEqual(str(compare.ROOT / "robots/piper") in cmd, xy)
                client = rtc.parse_args(cmd[cmd.index(str(compare.CLIENT)) + 1:])
                self.assertEqual(client.water_place_xy, xy)
                self.assertTrue(client.water_start_retry)
                group = "s8_adaptive_r070_xy_start" if xy else "s8_adaptive_r070_start"
                self.assertEqual(Path(client.log_dir).name, group)

    def test_summary_selects_new_groups(self):
        argv = ["compare", "summary", "8", "--adaptive", "--water-place-xy", "--water-start-retry"]
        with (TemporaryDirectory() as d, patch.object(compare, "LOGS", Path(d)),
              patch.object(sys, "argv", argv), patch.object(compare, "summarize") as report):
            for suffix in ("", "_start", "_xy", "_xy_start"):
                path = Path(d) / ("s8_adaptive_r070" + suffix) / "run_test.jsonl"
                path.parent.mkdir()
                path.touch()
            compare.main()
            report.assert_called_once_with(path)

    def test_summary_distinguishes_near_home_prediction_from_delayed_reach(self):
        reach = HOME.copy()
        reach[1] = .6
        rows = [
            {"event": "start", "args": {"execute_steps": 8, "water_start_retry": True, "water_place_xy": True}},
            {"event": "water_start_retry"},
            {"event": "water_grasp_memory"},
            {"event": "water_place_released", "error_mm": 4.4},
        ]
        for idx in range(3):
            actions = np.tile(HOME, (50, 1))
            if idx:
                actions[30:] = reach
            rows.extend([
                {"event": "chunk", "mode": "water_start_replan" if idx == 1 else "cold_start",
                 "chunk_id": idx, "startup_actions": actions.tolist()},
                {"event": "tick", "cmd": HOME.tolist(), "ts": idx, "chunk_id": idx, "read_idx": 12,
                 "state": (reach if idx == 2 else HOME).tolist()},
            ])
        with TemporaryDirectory() as directory, redirect_stdout(io.StringIO()) as report:
            path = Path(directory) / "run.jsonl"
            path.write_text("".join(json.dumps(row) + "\n" for row in rows))
            compare.summarize(path)
        self.assertIn("首次达到30°=2.0s", report.getvalue())
        self.assertIn("整块J2低于30°=1  读到30°节点前换块=1", report.getvalue())
        self.assertIn("确认松杯时偏差=4.4mm", report.getvalue())

    def test_summary_excludes_open_predictions_that_are_already_consumed(self):
        actions = np.tile(HOME, (50, 1))
        actions[3:, 6] = 0
        rows = [
            {"event": "start", "args": {"execute_steps": 8, "rtc_adaptive": True, "water_place_xy": True}},
            {"event": "water_place_ready", "tick": 100, "error_mm": 3.},
            {"event": "rtc_rejected", "reason": "first_free_overlap L_J2"},
            {"event": "rtc_dispatch", "reason": "overlap_retry", "d": 6, "d_uncapped": 8, "ts": 0.0},
            {"event": "chunk", "mode": "rtc_v3", "chunk_id": 10, "waiting_release": True,
             "first_free_idx": 6, "first_free_overlap_deg": 1.0, "rtt_ms": 270,
             "policy_actions": actions.tolist(), "controller_actions": actions.tolist()},
            {"event": "tick", "tick": 101, "ts": 1., "chunk_id": 10, "read_idx": 6, "cmd": actions[6].tolist()},
        ]
        with TemporaryDirectory() as directory, redirect_stdout(io.StringIO()) as report:
            path = Path(directory) / "run.jsonl"
            path.write_text("".join(json.dumps(row) + "\n" for row in rows))
            compare.summarize(path)
        self.assertIn("接续拒收=1  提前重试=1  缩短前缀=1", report.getvalue())
        self.assertIn("原始/可执行后缀=1/0", report.getvalue())


class AdaptiveHandoffTests(unittest.IsolatedAsyncioTestCase):
    def make_plan(self, *, moving=False):
        async def infer(obs):
            actions = np.tile(HOME, (50, 1))
            return rtc_reply(actions, obs), 1., 240.

        r = runner(infer, water_start_retry=True)
        self.addAsyncCleanup(r.close)
        r.prev_cmd = HOME.copy()
        r.active_actions = np.tile(HOME, (50, 1))
        if moving:
            r.active_actions[14:, 13] = .07
        r.trajectory = rtc.Continuation(HOME, np.zeros(14), r.active_actions, intervals=np.full(50, .10))
        r.cursor, r.trajectory_elapsed = 8, .8
        r.chunk_id = 0
        r.wall_delays.append(.30)
        return r

    def pending(self, r, actions, delay=8):
        suffix = r.active_actions[8:].copy()
        obs = {"rtc": dict(previous_actions=suffix, execution_horizon=8, inference_delay=delay)}
        done = asyncio.get_running_loop().create_future()
        done.set_result((rtc_reply(actions, obs), 1., 270.))
        r.pending = rtc.PendingChunk(done, "rtc_v3", 30, 8, delay, suffix, sent_at=rtc.time.monotonic()-.30)
        r.chunk_dispatched = True
        r.cursor, r.trajectory_elapsed = 11, 1.1

    async def test_check_first_free_before_splice_and_wait_for_fresh_retry(self):
        r = self.make_plan()
        # At r=3 the reply passed, but at d=8 the measured 22:09 conflict was 17.41°.
        proposal = r.active_actions.copy()
        proposal[3, 1] = np.deg2rad(7.70)
        proposal[8, 1] = np.deg2rad(17.41)
        self.pending(r, proposal)
        old = r.trajectory
        self.assertEqual(r._poll_pending(39), (None, {}))
        self.assertIs(r.trajectory, old)
        self.assertEqual(r.chunk_id, 0)
        self.assertTrue(np.all(r.active_actions[:, 1] == 0))
        rejection = r.run_log.event.call_args.kwargs
        self.assertAlmostEqual(rejection["reply_overlap_deg"], 7.70, places=3)
        self.assertAlmostEqual(rejection["first_free_overlap_deg"], 17.41, places=3)
        self.assertEqual(rejection["first_free_idx"], 8)
        self.assertIn("first_free_overlap L_J2", rejection["reason"])
        after = r.retry_after_us
        r._maybe_dispatch_next(39, {}, False, oldest_us=after)
        self.assertIsNone(r.pending)
        r.lag_holding = True
        r._maybe_dispatch_next(40, {}, False, oldest_us=after+1)
        self.assertIsNone(r.pending)
        r.lag_holding = False
        r._maybe_dispatch_next(41, {"frame": 41}, False, oldest_us=after+2)
        self.assertEqual(r.pending.dispatch_s, 11)
        await r.pending.task
        self.assertEqual(r.infer_chunk.await_args.args[0]["frame"], 41)
        self.assertEqual(r.run_log.event.call_args.kwargs["reason"], "overlap_retry")
        self.assertEqual(r.overlap_retries, 1)
        res, info = r._poll_pending(42)
        self.assertEqual(info["alignment"]["first_free_overlap_deg"], 0)
        self.assertEqual(r.overlap_retries, 0)

    async def test_direct_seam_jump_and_exhausted_overlap_rejected(self):
        r = self.make_plan()
        # The same-index values agree. The actual last committed node is at zero.
        r.active_actions[16, 7] = .2
        proposed = np.tile(HOME, (50, 1))
        proposed[8, 7] = .2
        self.pending(r, proposed)
        self.assertEqual(r._poll_pending(39), (None, {}))
        self.assertIn("handoff_step R_J1", r.run_log.event.call_args.kwargs["reason"])
        self.pending(r, proposed)
        r.cursor = 50
        self.assertEqual(r._poll_pending(70), (None, {}))
        self.assertIn("overlap_exhausted", r.run_log.event.call_args.kwargs["reason"])

    async def test_stop_early_retries_at_two_or_when_overlap_runs_out(self):
        r = self.make_plan()
        bad = np.tile(HOME, (50, 1))
        bad[:, 1] = .21
        self.pending(r, bad)
        for attempt in range(3):
            self.assertEqual(r._poll_pending(39 + attempt), (None, {}))
            r._maybe_dispatch_next(40 + attempt, {}, False, oldest_us=rtc.time.time_ns()//1000+1000)
            if attempt < 2:
                await r.pending.task
                future = asyncio.get_running_loop().create_future()
                future.set_result((rtc_reply(bad, r.infer_chunk.await_args.args[0]), 1., 270.))
                r.pending.task = future
        self.assertIsNone(r.pending)
        self.assertEqual(r.infer_chunk.await_count, 2)
        self.assertEqual(r.overlap_retries, 2)
        r = self.make_plan()
        r.retry_after_us = 1
        r.chunk_dispatched = True
        r.cursor, r.trajectory_elapsed = 49, 4.9
        r._maybe_dispatch_next(120, {}, False, oldest_us=2)
        self.assertIsNone(r.pending)
        r.cursor = 50
        r._maybe_dispatch_next(121, {}, True, oldest_us=3)
        r._maybe_dispatch_next(122, {}, True, oldest_us=4)
        self.assertEqual(r.pending.mode, "recovery_cold_start")

    async def test_cap_only_when_gripper_transition_is_clear(self):
        for moving in (False, True):
            r = self.make_plan(moving=moving)
            r._maybe_dispatch_next(24, {}, False)
            await r.pending.task
            row = r.run_log.event.call_args.kwargs
            self.assertEqual((row["d_uncapped"], row["d_proj"], row["gripper_transition"]), (8, 4, moving))
            self.assertEqual(r.pending.delay, 8 if moving else 5)
            self.assertEqual(r.infer_chunk.await_args.args[0]["rtc"]["inference_delay"], r.pending.delay)

    def test_never_preserve_a_consumed_opening_or_a_single_outlier(self):
        proposal = np.tile(HOME, (50, 1))
        proposal[6:, 6] = 0
        proposal[21:23, 6] = .1
        original = proposal.copy()
        self.assertIsNone(rtc._RtcV3Runner._preserve_opening(proposal, 6))
        np.testing.assert_array_equal(original, proposal)
        proposal[23, 6] = .095
        self.assertEqual(rtc._RtcV3Runner._preserve_opening(proposal, 6), 21)
        np.testing.assert_array_equal(original[:21], proposal[:21])
        np.testing.assert_array_equal(proposal[21:, 6], np.float32(.1))


class StartTests(unittest.IsolatedAsyncioTestCase):
    def test_two_retries_only_with_fresh_open_stationary_feedback(self):
        w = rtc.WaterStart()
        for i in range(130):
            self.assertFalse(w.retry(i, "ready", HOME, HOME, [1]))
        times = [i for i in range(130, 600) if w.retry(i, "ready", HOME, HOME, [i])]
        self.assertEqual(times, [143, 263])
        for gripper in (6, 13):
            w = rtc.WaterStart()
            state = HOME.copy()
            state[gripper] = .070
            for i in range(140):
                self.assertFalse(w.retry(i, "ready", state, HOME, [i+1]))
            state[gripper] = .1
            state[1] = .65
            self.assertFalse(w.retry(140, "ready", state, HOME, [141]))
            self.assertFalse(w.active)

    def test_no_retry_while_moving_or_after_grasp(self):
        w = rtc.WaterStart()
        for i in range(220):
            state = HOME.copy()
            state[1] = .1 * (i % 2)
            self.assertFalse(w.retry(i, "ready", state, state, [i+1]))
        self.assertFalse(w.retry(220, "cup_held", HOME, HOME, [221]))
        self.assertFalse(w.active)

    def test_delay_only_consistent_reaches_with_open_grippers_and_room_for_reply(self):
        actions = np.tile(HOME, (50, 1))
        dispatch = rtc.WaterStart.dispatch_min
        self.assertEqual(dispatch(actions, 10), 0)
        actions[20:, 1] = np.linspace(0, 1.4, 30)
        self.assertEqual(dispatch(actions, 10), 22)
        self.assertEqual(dispatch(actions, 42), 0)
        actions[25, 6] = .075
        self.assertEqual(dispatch(actions, 10), 0)
        actions[25, 6] = .1
        actions[3, 1] = .12
        self.assertEqual(dispatch(actions, 10), 0)
        actions[:, 1] = np.linspace(0, 2, 50)
        self.assertEqual(dispatch(actions, 10), 0)

    async def test_start_waits_for_new_observations_and_discards_in_flight_reply(self):
        actions = np.tile(HOME, (50, 1))
        actions[20:, 1] = np.linspace(0, 1.4, 30)

        async def infer(obs):
            return {"actions": actions}, 1., 215.

        r = runner(infer, water_start_retry=True)
        self.addAsyncCleanup(r.close)
        r.prev_cmd = HOME.copy()
        r.active_actions = np.tile(HOME, (50, 1))
        r.chunk_id = 7
        old = asyncio.get_running_loop().create_future()
        r.pending = rtc.PendingChunk(old, "rtc_v3", 100, 8, 10, r.active_actions)
        water = SimpleNamespace(phase="ready")
        for tick in range(106, 121):
            r.observe_water(tick, water, None, HOME, [tick], [tick])
        self.assertEqual(r.water_replan, "water_start")
        self.assertTrue((await r.step(120, HOME, {}, oldest_us=120))[-1].endswith("_hold"))
        old.set_result(({"actions": actions + 1}, 1., 210.))
        await r.step(121, HOME, {}, oldest_us=120)
        self.assertIsNone(r.pending)
        r.infer_chunk.assert_not_awaited()
        await r.step(122, HOME, {"state": HOME}, oldest_us=121)
        await r.pending.task
        _, cmd, chunk, idx, hold = await r.step(123, HOME, {}, oldest_us=122)
        np.testing.assert_array_equal(cmd, HOME)
        self.assertEqual((chunk, idx, hold), (8, 0, None))
        self.assertNotIn("rtc", r.infer_chunk.await_args.args[0])
        self.assertEqual(r.start_dispatch_at, 22)
        logged = [c.kwargs for c in r.run_log.event.call_args_list if c.args[0] == "chunk"]
        np.testing.assert_array_equal(logged[0]["startup_actions"], actions)


# Rounded measured left-arm states from 21:23:28 and the incoming command.
GRASP = np.array([-.388301, 2.237338, -.848666, -.037141, -1.144412, .029269, .0729,
                  .007959, .055693, -.014818, -.051121, .153990, .074316, .0996], dtype=np.float32)
LIFT = np.array([-.38598, 1.757477, -.410309, .286129, -1.188953, -.094283, .0729,
                 -.000419, 2.361937, -1.3649, .121143, -.833569, -.125559, .0617], dtype=np.float32)
APPROACH = np.array([-.289079, 2.036241, -.646802, .307667, -1.189128, -.045361, .0729,
                     -.09725, 1.920438, -.814528, .008849, -1.013024, -.012758, .0996], dtype=np.float32)
COMMAND = np.array([-.282537, 2.057375, -.662765, .293029, -1.215955, -.030765, 0,
                    -.103802, 1.913127, -.813401, .001234, -1.014143, -.003846, .1], dtype=np.float32)


@unittest.skipUnless(importlib.util.find_spec("rollio_device_piper") and importlib.util.find_spec("pinocchio"),
                     "requires the PiPER driver venv and Pinocchio")
class PlacementTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.events = []
        self.p = rtc.WaterPlacement(lambda name, **kw: self.events.append((name, kw)))
        self.tick = 0

    def feed(self, phase, state, count=1, cmd=COMMAND):
        for _ in range(count):
            self.tick += 1
            self.p.observe(self.tick, phase, state, cmd, [self.tick]*4)

    def remember(self):
        self.feed("cup_held", GRASP, 3)
        self.feed("pouring", LIFT)
        self.assertTrue(self.p.lifted)

    def plan(self):
        self.remember()
        self.feed("bottle_released", APPROACH, 9)
        self.assertEqual(self.p.stage, "watch")
        self.feed("bottle_released", APPROACH)
        self.assertEqual(self.p.stage, "align")

    def test_one_stable_measured_reference_per_grasp(self):
        self.feed("cup_held", GRASP)
        for i in range(4):
            self.p.observe(1, "cup_held", GRASP, COMMAND, [1, 2+i])
        self.assertIsNone(self.p.grasp)
        self.feed("cup_held", GRASP, 2)
        self.feed("cup_held", LIFT)
        self.assertEqual(len(self.events), 1)
        self.assertEqual(self.events[0][0], "water_grasp_memory")
        np.testing.assert_array_equal(self.p.grasp_q, GRASP[:6])
        self.assertAlmostEqual(self.p.grasp[2], .05006, places=4)
        with self.assertRaisesRegex(RuntimeError, "lost grasp"):
            self.feed("ready", HOME)

    def test_reject_high_anchor_missing_lift_and_unstable_grip(self):
        with self.assertRaisesRegex(RuntimeError, "grasp height"):
            self.feed("cup_held", APPROACH, 3)
        self.feed("ready", HOME)
        self.feed("cup_held", GRASP, 3)
        with self.assertRaisesRegex(RuntimeError, "missing lift"):
            self.feed("bottle_released", APPROACH, 10)
        self.feed("ready", HOME)
        self.feed("cup_held", GRASP)
        with self.assertRaisesRegex(RuntimeError, "moved before"):
            self.feed("cup_held", LIFT)

    def test_no_low_sideways_move_or_early_opening(self):
        self.remember()
        with self.assertRaisesRegex(RuntimeError, "too low"):
            self.feed("bottle_released", GRASP)
        with self.assertRaisesRegex(RuntimeError, "opening"):
            self.p.check_command(HOME)
        with self.assertRaisesRegex(RuntimeError, "unexpected cup release"):
            self.feed("both_released", HOME)
        with self.assertRaisesRegex(RuntimeError, "approach too fast"):
            self.p._stop_target(COMMAND, np.full(14, .03))

    def test_low_travel_checks_feedback_and_the_outgoing_sample(self):
        self.feed("cup_held", GRASP, 3)
        lateral = GRASP.copy()
        lateral[0] += .10  # about 48 mm at unchanged height
        with self.assertRaisesRegex(RuntimeError, "low lateral travel .*command"):
            self.p.check_command(lateral)
        with self.assertRaisesRegex(RuntimeError, "low lateral travel .*feedback"):
            self.feed("cup_held", lateral)
        self.assertEqual([fields["source"] for event, fields in self.events if event == "water_lift_stop"],
                         ["command", "feedback"])

    def test_lift_needs_measured_progress_even_when_target_is_high(self):
        self.feed("cup_held", GRASP, 3)
        self.p.check_command(LIFT)
        self.feed("cup_held", GRASP, 89, LIFT)
        with self.assertRaisesRegex(RuntimeError, "insufficient lift"):
            self.feed("cup_held", GRASP, cmd=LIFT)
        self.assertEqual(self.events[-1][1]["elapsed_ticks"], 90)

    def test_lift_cannot_stall_just_above_clearance(self):
        self.feed("cup_held", GRASP, 3)
        self.assertTrue(.010 < self.p.pose(APPROACH)[2] - self.p.grasp[2] < .050)
        self.feed("cup_held", APPROACH, 179)
        with self.assertRaisesRegex(RuntimeError, "insufficient lift"):
            self.feed("cup_held", APPROACH)

    def test_unstable_grasp_cannot_keep_moving_without_a_reference(self):
        unstable = GRASP.copy()
        unstable[6] = .081
        self.feed("cup_held", unstable, 90)
        with self.assertRaisesRegex(RuntimeError, "unstable grasp"):
            self.feed("cup_held", unstable)

    def test_pause_if_grip_lost_and_reject_drift_before_release(self):
        self.plan()
        dropped = APPROACH.copy()
        dropped[6] = .010
        with self.assertRaisesRegex(RuntimeError, "cup grip"):
            self.feed("bottle_released", dropped)
        self.p.stage = "descend"
        with self.assertRaisesRegex(RuntimeError, "descent corridor"):
            self.feed("bottle_released", APPROACH)
        off_axis = GRASP.copy()
        off_axis[5] += .18
        with self.assertRaisesRegex(RuntimeError, "descent corridor"):
            self.feed("bottle_released", off_axis)
        bad = COMMAND.copy()
        bad[6] = .1
        with self.assertRaisesRegex(RuntimeError, "unsafe descent"):
            self.p.check_command(bad)

    def test_braking_keeps_grips_and_respects_incoming_acceleration(self):
        delta = np.zeros(14)
        delta[[0, 6, 7]] = [.008, .003, -.004]
        self.remember()
        final = self.p._stop_target(COMMAND, delta)
        sent = np.stack([COMMAND - delta, COMMAND, *self.p.brake, final])
        np.testing.assert_allclose(sent[1:, 6], COMMAND[6])
        self.assertLessEqual(np.abs(np.diff(sent[:, :6], n=2, axis=0)).max() * 900, 3)

    def test_at_rest_required_and_tracking_timeout(self):
        self.plan()
        np.testing.assert_array_equal(self.p.advance(False), COMMAND)
        self.feed("bottle_released", APPROACH, 3)
        self.p.advance(True)
        self.assertEqual(self.p.step_index, 0)
        self.p.advance(False)
        self.assertEqual(self.p.step_index, 1)
        self.p.observe(100, "bottle_released", APPROACH, COMMAND, [self.tick])
        self.p.advance(False)
        self.assertEqual(self.p.step_index, 1)
        with self.assertRaisesRegex(RuntimeError, "bottle release"):
            self.feed("bottle_released", LIFT)
        drift = LIFT.copy()
        drift[13] = .1
        with self.assertRaisesRegex(RuntimeError, "tracking"):
            self.feed("bottle_released", drift)
        with self.assertRaises(TimeoutError):
            self.p.observe(self.p.deadline, "bottle_released", APPROACH, COMMAND, [999])

    def ready_for_release(self):
        self.plan()
        self.p.stage = "descend"
        state = GRASP.copy()
        state[7:] = self.p.held[7:]
        cmd = state.copy()
        cmd[6] = self.p.held[6]
        self.feed("bottle_released", state, 4, cmd)
        self.assertTrue(self.p.waiting_release)
        return state, cmd

    def test_release_retry_needs_stable_grip_and_fresh_measurements(self):
        state, cmd = self.ready_for_release()
        self.tick += 90
        self.feed("bottle_released", state, 4, cmd)
        self.assertFalse(self.p.retry_release())
        self.feed("bottle_released", state, 1, cmd)
        self.p.observe(self.tick, "bottle_released", state, cmd, [self.tick]*4)
        self.assertFalse(self.p.retry_release())
        opening = cmd.copy()
        opening[6] = .080
        self.feed("bottle_released", state, 1, opening)
        self.assertFalse(self.p.retry_release())
        self.feed("bottle_released", state, 5, cmd)
        self.assertTrue(self.p.retry_release())

    async def test_late_opening_from_fresh_retry_can_finish_before_another_request(self):
        state, closed = self.ready_for_release()
        original_deadline = self.p.deadline
        unguided = []

        async def infer(obs):
            pred = np.tile(closed, (50, 1))
            if "rtc" in obs:
                return rtc_reply(pred, obs), 1., 215.
            unguided.append(obs["frame"])
            if len(unguided) == 2:
                # Late release, followed by a conflicting re-grasp.
                pred[31:38, 6] = np.linspace(.01, .098, 7)
                pred[38:41, 6] = .098
            return {"actions": pred}, 1., 215.

        r = runner(infer, water_place_xy=True)
        self.addAsyncCleanup(r.close)
        r.place = self.p
        r.prev_cmd = closed
        r.active_actions = np.tile(closed, (50, 1))
        r._begin_water_replan("water_place", self.tick)
        water = rtc.WaterCycle()
        water.phase = "bottle_released"
        guarded_chunk = None
        for tick in range(self.tick+1, 500):
            phase = water.observe(state, [tick]*4, [tick]*3)
            r.observe_water(tick, water, phase, state, [tick]*4, [tick]*3)
            if r.release_width_m is not None:
                break
            _, cmd, chunk, _, _ = await r.step(tick, state, {"frame": tick}, oldest_us=tick)
            np.testing.assert_allclose(cmd[:6], closed[:6], atol=1e-6)
            np.testing.assert_allclose(cmd[7:], closed[7:], atol=1e-6)
            self.assertLessEqual(cmd[6], .098001)
            if r.opening_idx is not None:
                self.assertEqual(r.opening_idx, 37)
                guarded_chunk = chunk if guarded_chunk is None else guarded_chunk
                self.assertEqual(guarded_chunk, chunk)
                self.assertIsNone(r.pending)
            if r.pending:
                await r.pending.task
            state = cmd.copy()
            state[6] = max(state[6], GRASP[6])
        self.assertEqual(self.p.stage, "released")
        self.assertIsNotNone(guarded_chunk)
        self.assertEqual(len(unguided), 2)
        self.assertEqual(self.p.deadline, original_deadline)
        logged = [c.kwargs for c in r.run_log.event.call_args_list if c.args[0] == "chunk"]
        self.assertEqual(logged[-1]["mode"], "water_place_retry_replan")
        self.assertEqual(logged[-1]["policy_actions"][-1][6], 0)
        self.assertAlmostEqual(logged[-1]["controller_actions"][-1][6], .098)
        self.assertEqual(logged[-1]["protected_open_idx"], 37)

    async def test_closed_policy_never_forces_open_or_resets_timeout(self):
        state, closed = self.ready_for_release()
        deadline = self.p.deadline

        async def infer(obs):
            pred = np.tile(closed, (50, 1))
            return (rtc_reply(pred, obs) if "rtc" in obs else {"actions": pred}), 1., 215.

        r = runner(infer, water_place_xy=True)
        self.addAsyncCleanup(r.close)
        r.place = self.p
        r.prev_cmd = closed
        r.active_actions = np.tile(closed, (50, 1))
        r._begin_water_replan("water_place", self.tick)
        water = SimpleNamespace(phase="bottle_released")
        for tick in range(self.tick+1, deadline):
            r.observe_water(tick, water, None, state, [tick]*4, [tick]*3)
            _, cmd, _, _, _ = await r.step(tick, state, {}, oldest_us=tick)
            self.assertAlmostEqual(cmd[6], closed[6])
            if r.pending:
                await r.pending.task
        self.assertEqual(self.p.release_retries, 2)
        self.assertEqual(self.p.deadline, deadline)
        with self.assertRaisesRegex(TimeoutError, "waiting for release"):
            r.observe_water(deadline, water, None, state, [deadline]*4, [deadline]*3)

    async def test_ideal_following_with_bad_xy_early_open_then_attempted_regrasp(self):
        self.plan()
        p = self.p

        async def infer(obs):
            pred = np.tile(COMMAND, (50, 1))
            # Deliberately aim off the pad, move the right arm, open before
            # arriving, then attempt to withdraw and close again after release.
            pred[:, :6] = np.linspace(r.prev_cmd[:6], GRASP[:6], 50)
            pred[:, 0] += .06
            pred[:, 7] += .1
            pred[:, 6] = .1
            if p.stage == "released":
                pred[:, 6] = 0
            if "rtc" in obs:
                n = obs["rtc"]["inference_delay"]
                pred[:n] = obs["rtc"]["previous_actions"][:n]
                return rtc_reply(pred, obs), 1., 215.
            return {"actions": pred}, 1., 215.

        r = runner(infer, water_place_xy=True, water_start_retry=True)
        self.addAsyncCleanup(r.close)
        r.place = p
        r.prev_cmd = COMMAND.copy()
        r.active_actions = np.tile(COMMAND, (50, 1))
        r.chunk_id = 15
        r._install_trajectory(r.active_actions, 0)
        old = asyncio.get_running_loop().create_future()
        old.set_result(({"actions": r.active_actions + 1.0}, 1., 90.))
        r.pending = rtc.PendingChunk(old, "rtc_v3", 10, 8, 10, r.active_actions)
        water = rtc.WaterCycle()
        water.phase = "bottle_released"
        held = []
        for tick in range(20, 850):
            state = r.prev_cmd.copy()
            state[6] = max(state[6], GRASP[6])
            phase = water.observe(state, [tick]*4, [tick]*3)
            r.observe_water(tick, water, phase, state, [tick]*4, [tick]*3)
            prev = r.prev_cmd.copy()
            _, cmd, chunk, _, reason = await r.step(tick, state, {"state": state}, oldest_us=tick)
            self.assertLessEqual(np.abs((cmd-prev)[:6]).max(), .045)
            if p.stage == "align":
                self.assertEqual((chunk, reason), (15, "water_xy_move"))
                held.append(cmd)
                np.testing.assert_array_equal(cmd[6:], COMMAND[6:])
                self.assertGreaterEqual(p.pose(cmd)[2] - p.grasp[2], .025)
            if p.stage == "descend":
                self.assertLess(np.linalg.norm(p.pose(cmd)[:2]-p.grasp[:2]), .003)
                np.testing.assert_allclose(cmd[7:], COMMAND[7:], atol=1e-6)
                if not p.ready:
                    self.assertAlmostEqual(cmd[6], COMMAND[6])
                else:
                    np.testing.assert_allclose(cmd[:6], p.release_q, atol=1e-6)
            if r.pending:
                await r.pending.task
            if r.release_width_m and not r.water_replan:
                self.assertGreaterEqual(r.active_actions[:, 6].min(), .090)
                break
        self.assertEqual(p.stage, "released")
        self.assertIsNotNone(r.release_width_m)
        self.assertLessEqual(np.abs(np.diff(np.stack(held), n=2, axis=0)).max()*900, .50)
        self.assertEqual([name for name, _ in self.events], [
            "water_grasp_memory", "water_xy_plan", "water_xy_aligned", "water_place_ready", "water_place_released",
        ])
        modes = [c.kwargs["mode"] for c in r.run_log.event.call_args_list if c.args[0] == "chunk"]
        self.assertEqual([m for m in modes if m != "rtc_v3"],
                         ["water_xy_replan", "water_place_replan", "water_release_replan"])
        self.assertEqual(sum("rtc" not in call.args[0] for call in r.infer_chunk.await_args_list), 3)
