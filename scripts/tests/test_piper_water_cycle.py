"""Offline tests of the measured water-pouring sequence and launcher selection."""

import io
import json
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from scripts import compare_piper_pi05_rtc as compare
from scripts import run_piper_pi05_rtc_client as rtc


def pose(left=100, right=100, l2=0, r2=0, r4=0):
    state = np.zeros(14, dtype=np.float32)
    state[[6, 13]] = np.array([left, right]) / 1000
    state[[1, 8, 10]] = np.deg2rad([l2, r2, r4])
    return state


HOME = pose()
CUP = pose(73, 100, 110)
TILT = pose(73, 60, 105, 110, -55)
UPRIGHT = pose(73, 100, 105, 130, 5)
OPEN = pose(100, 100, 130, 100)


class WaterCycleTests(unittest.TestCase):
    def setUp(self):
        self.cycle = rtc.WaterCycle()
        self.stamp = 0

    def feed(self, state, count=3):
        phases = []
        for _ in range(count):
            self.stamp += 33_333
            phase = self.cycle.observe(state, [self.stamp] * 4, [self.stamp - 10_000] * 3)
            if phase:
                phases.append(phase)
        return phases

    def test_steady_opening_and_new_images_required_even_if_already_open(self):
        self.assertEqual(self.feed(pose(99, 99), 5), [])
        barrier = self.cycle.stable_after_us
        self.assertEqual(barrier, self.stamp)
        self.stamp += 33_333
        self.assertIsNone(self.cycle.observe(pose(99, 99), [self.stamp] * 4, [self.stamp, barrier, self.stamp]))
        self.assertEqual(self.feed(pose(99, 99), 1), ["ready"])

    def test_cached_robot_samples_and_oscillation_do_not_count(self):
        self.feed(HOME, 1)
        for i in range(10):
            self.assertIsNone(self.cycle.observe(HOME, [self.stamp] + [self.stamp + i] * 3, [self.stamp + i] * 3))
        self.assertIsNone(self.cycle.stable_after_us)
        for i in range(10):
            self.assertEqual(self.feed(pose(99 + i % 2), 1), [])
        self.assertIsNone(self.cycle.stable_after_us)
        self.assertEqual(self.feed(pose(99.2), 5), [])
        self.assertIsNotNone(self.cycle.stable_after_us)
        self.feed(pose(99.2, 98.9), 1)
        self.assertIsNone(self.cycle.stable_after_us)
        self.assertEqual(self.feed(HOME, 5), [])
        self.assertEqual(self.feed(HOME, 1), ["ready"])

    def test_home_empty_grasp_and_missing_pour_are_not_completion(self):
        self.assertEqual(self.feed(HOME, 30), ["ready"])
        for state in (pose(0, 100), pose(0, 0, 100, 100, -60), TILT, UPRIGHT, OPEN, HOME,
                      CUP, pose(73, 60, 100, 100, -10), UPRIGHT, OPEN, HOME):
            self.assertNotIn("complete", self.feed(state))
        self.assertEqual(self.cycle.phase, "ready")

    def test_release_while_tilted_or_out_of_order_cannot_finish(self):
        self.feed(HOME, 6)
        self.feed(CUP)
        self.feed(TILT)
        self.feed(pose(73, 100, 110, 110, -60))
        self.assertEqual(self.cycle.phase, "pouring")
        self.feed(pose(100, 60, 110, 110))
        self.feed(OPEN)
        self.assertEqual(self.feed(HOME, 10), [])
        self.assertEqual(self.cycle.phase, "ready")

    def test_requires_sustained_feedback_and_both_arms_home_after_release(self):
        self.feed(HOME, 6)
        self.assertEqual(self.feed(CUP), ["cup_held"])
        self.assertEqual(self.feed(TILT, 2), [])
        self.assertEqual(self.feed(UPRIGHT), [])
        self.assertEqual(self.feed(TILT), ["pouring"])
        self.assertEqual(self.feed(UPRIGHT), ["bottle_released"])
        self.assertEqual(self.feed(OPEN), ["both_released"])
        self.assertEqual(self.feed(UPRIGHT), ["bottle_released"])
        self.assertEqual(self.feed(OPEN), ["both_released"])
        self.assertEqual(self.feed(HOME, 2), [])
        wrist_out = HOME.copy()
        wrist_out[12] = 0.2
        self.assertEqual(self.feed(wrist_out), [])
        self.assertEqual(self.feed(HOME, 2), [])
        self.assertEqual(self.feed(pose(l2=6.5)), [])
        self.assertEqual(self.feed(pose(l2=5.5), 1), ["complete"])
        self.assertEqual(self.feed(HOME), [])


class WaterLauncherTests(unittest.TestCase):
    def test_summary_separates_predicted_regrasp_from_command_and_feedback(self):
        rows = [
            {"event": "start", "args": {"execute": True, "rtc_adaptive": True}},
            {"event": "tick", "tick": 0, "ts": 0, "cmd": UPRIGHT.tolist(), "state": UPRIGHT.tolist()},
            {"event": "water_release_latched", "tick": 1},
            {"event": "water_release_hold", "tick": 1, "ts": 1, "cmd": OPEN.tolist(), "state": OPEN.tolist()},
            {"event": "chunk", "chunk_id": 5, "mode": "water_release_replan", "predicted_left_m": [.096, .003]},
            {"event": "tick", "tick": 2, "ts": 2, "cmd": OPEN.tolist(), "state": UPRIGHT.tolist()},
        ]
        with TemporaryDirectory() as directory:
            path = Path(directory) / "release.jsonl"
            path.write_text("".join(json.dumps(row) + "\n" for row in rows))
            with redirect_stdout(io.StringIO()) as log:
                compare.summarize(path)
        self.assertIn("松杯保护  持位tick=1  无前缀重规划接入=1  含回夹预测的块=1", log.getvalue())
        self.assertIn("左爪低于85mm的周期数 指令/实测=0/1", log.getvalue())

    def test_cycle_requires_live_startup_opening_at_demonstrated_rate_and_width(self):
        live = ["--execute", "--require-open-grippers"]
        for options in ([], ["--execute"], [*live, "--no-open-grippers-on-start"],
                        [*live, "--probe-server"], [*live, "--gripper-max-m", "0.09"],
                        [*live, "--action-hz", "20"]):
            with self.subTest(options=options), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                rtc.parse_args(["--water-cycle", *options])

    def test_only_live_water_profiles_enable_the_cycle_in_all_modes(self):
        for config in ("book-cup", "ww-water-h50", "ww-water-h50-trimmed"):
            task = compare.load_task(compare.ROOT / f"config/piper-pi05-{config}.json")
            for live in (False, True):
                for options in ({}, {"sync": True}, {"adaptive": True}, {"direct": True},
                                {"fast_c2": True, "align_prefix": True}):
                    with self.subTest(config=config, live=live, options=options):
                        args = rtc.parse_args(compare.client_args(8, live, compare.LOGS, seconds=None,
                                                                  task=task, **options))
                        self.assertEqual(args.water_cycle, live and config.startswith("ww-water"))

    def test_summary_distinguishes_water_stop_from_tick_limit(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "cycle.jsonl"
            for sync in (True, False):
                rows = [{"event": "start", "args": {"execute": True, "no_rtc": sync, "max_ticks": 5400}},
                        {"event": "stop", "error": None, "reason": "water_cycle_complete"}]
                path.write_text("".join(json.dumps(row) + "\n" for row in rows))
                with redirect_stdout(io.StringIO()) as log:
                    compare.summarize(path)
                self.assertIn("倒水动作收尾完成", log.getvalue())

                rows[1:] = [{"event": "water_phase", "phase": "bottle_released"},
                            {"event": "stop", "error": None}]
                path.write_text("".join(json.dumps(row) + "\n" for row in rows))
                with redirect_stdout(io.StringIO()) as log:
                    compare.summarize(path)
                self.assertIn("已到上限  倒水最后阶段=bottle_released", log.getvalue())
                self.assertNotIn("收尾完成", log.getvalue())
