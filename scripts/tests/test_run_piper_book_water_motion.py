import asyncio
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import run_piper_book_water_motion as motion
from run_piper_book_water_client import ACTION_NAMES, STATE_NAMES


class FakeArm:
    def __init__(self, side):
        self.side = side
        self.limits = SimpleNamespace(minimum=(-1, 0, -1, -1, -1, -1), maximum=(1,) * 6)
        self.stroke = 0.10
        self.joints = np.zeros(6)
        self.commands = []

    def in_mode(self, mode):
        return mode == motion.FOLLOWING

    def feedback(self):
        return self.joints.copy()

    def send(self, joints, width, enabled):
        self.joints = joints
        self.commands.append((joints, width, enabled))

    def gripper_action(self, since_us):
        return None


class SynchronousMotionTests(unittest.IsolatedAsyncioTestCase):
    async def test_thirty_step_chunk_clips_right_joint_below_limit(self):
        names = tuple(sorted(ACTION_NAMES))
        actions = np.zeros((50, 16), dtype=np.float32)
        actions[:, names.index("piper_right__arm.joint_position_target.1")] = -0.116
        for side in ("left", "right"):
            actions[:, names.index(f"piper_{side}__gripper.parallel_width_and_enable.1")] = 1.0
        robots = (FakeArm("left"), FakeArm("right"))
        await motion.execute(
            robots, SimpleNamespace(action_names=names), dict.fromkeys(STATE_NAMES, 0.0),
            actions, time.monotonic(), 30, lambda: False,
        )

        for robot in robots:
            self.assertEqual(len(robot.commands), 30)
            for joints, _, enabled in robot.commands:
                self.assertTrue(enabled)
                self.assertGreaterEqual(joints[1], 0.0)

    async def test_start_checks_report_joint_and_cause_without_actuation(self):
        names = tuple(sorted(ACTION_NAMES))
        schema = SimpleNamespace(action_names=names)
        right = FakeArm("right")
        for drift, target, diagnostic in (
            (0.06, 0.0, r"capture-to-live J1 0\.0600 rad \(max 0\.05\)"),
            (0.0, 0.13, r"live-to-first-bounded-target J4 0\.1300 rad \(max 0\.12\)"),
        ):
            with self.subTest(drift=drift, target=target):
                left = FakeArm("left")
                left.joints[0] = drift
                actions = np.zeros((50, 16), dtype=np.float32)
                actions[0, names.index("piper_left__arm.joint_position_target.3")] = target
                with self.assertRaisesRegex(motion.StartPoseMismatch, diagnostic):
                    await motion.execute(
                        (left, right), schema, dict.fromkeys(STATE_NAMES, 0.0),
                        actions, time.monotonic(), 30, lambda: False,
                    )
                self.assertFalse(left.commands)
                self.assertFalse(right.commands)

    async def test_tracking_tolerance_allows_small_lag_and_stops_both_arms_above_limit(self):
        class LaggingArm(FakeArm):
            def feedback(self):
                measured = super().feedback()
                if len(self.commands) == 6:
                    measured[4] += self.lag
                return measured

        for lag, options, stops in (
            (0.1662, {}, True),
            (0.1662, {"tracking_tolerance_rad": 0.18}, False),
            (0.1801, {"tracking_tolerance_rad": 0.18}, True),
        ):
            with self.subTest(lag=lag, options=options):
                left, right = LaggingArm("left"), FakeArm("right")
                left.lag = lag
                execution = motion.execute(
                    (left, right), SimpleNamespace(action_names=ACTION_NAMES),
                    dict.fromkeys(STATE_NAMES, 0.0), np.zeros((50, 16)),
                    time.monotonic(), 8, lambda: False, chunk=36, **options,
                )
                if stops:
                    with self.assertRaisesRegex(
                        RuntimeError, rf"Chunk 36, step 7: left PiPER .* at J5: .*error {lag:.4f} rad"
                    ):
                        await execution
                else:
                    result = await execution
                    self.assertAlmostEqual(result["left"]["max_tracking_error_rad"], lag)
                expected = 6 if stops else 8
                self.assertEqual(len(left.commands), expected)
                self.assertEqual(len(right.commands), expected)

    async def test_sync_loop_retries_only_start_pose_errors_and_closes_connection(self):
        class RequestCancelled(Exception):
            pass

        mismatch = motion.StartPoseMismatch("left start pose mismatch")
        for chunks, side_effect, attempts, error in (
            (2, None, 2, None),
            (1, RuntimeError("execution failed"), 1, "execution failed"),
            (1, [mismatch, {}], 2, None),
            (1, [mismatch] * 3, 3, "Chunk 1 rejected after 3 fresh predictions"),
            (0, None, 3, None),
        ):
            with self.subTest(chunks=chunks, attempts=attempts, error=error):
                connection = SimpleNamespace(close=AsyncMock())
                modules = {
                    "lerobot.remote_inference.client": SimpleNamespace(RequestCancelled=RequestCancelled),
                    "rollio_policy_client": SimpleNamespace(
                        Client=SimpleNamespace(connect=AsyncMock(return_value=connection))
                    ),
                }
                arguments = SimpleNamespace(chunks=chunks, steps=30, rollio_url="local", task="test", preview_dir=None)
                arguments.tracking_tolerance_rad = 0.18
                client = SimpleNamespace(schema=object(), infer=lambda *args, **kwargs: object())
                observations = ({}, {}, time.monotonic())
                execute = AsyncMock(return_value={}, side_effect=side_effect)

                def cancelled():
                    return chunks == 0 and execute.await_count >= attempts

                async def capture_fresh(after, consumer, stop_requested):
                    if stop_requested():
                        raise motion.StopRequested()
                    return observations

                capture = AsyncMock(side_effect=capture_fresh)

                async def receive(*args):
                    await asyncio.Future()

                async def call(func, *args, **kwargs):
                    return func(*args, **kwargs)

                with (
                    patch.dict(sys.modules, modules),
                    patch.object(motion.asyncio, "to_thread", call),
                    patch.object(motion.RollioObservations, "receive", receive),
                    patch.object(motion.RollioObservations, "capture", capture),
                    patch.object(motion, "execute", execute),
                ):
                    if chunks == 0:
                        with self.assertRaises(motion.StopRequested):
                            await motion.run_sync(arguments, client, (), cancelled)
                    elif error is None:
                        await motion.run_sync(arguments, client, (), cancelled)
                    else:
                        with self.assertRaisesRegex(RuntimeError, error):
                            await motion.run_sync(arguments, client, (), cancelled)
                self.assertEqual(capture.await_count, attempts + (chunks == 0))
                self.assertEqual(execute.await_count, attempts)
                expected_chunks = [1] * attempts if chunks == 1 else list(range(1, attempts + 1))
                self.assertEqual([call.kwargs["chunk"] for call in execute.await_args_list], expected_chunks)
                self.assertTrue(all(call.kwargs["tracking_tolerance_rad"] == 0.18 for call in execute.await_args_list))
                self.assertEqual(
                    [call.args[0] for call in capture.await_args_list],
                    sorted({call.args[0] for call in capture.await_args_list}),
                )
                connection.close.assert_awaited_once()
