"""Pure-NumPy ARX RTC core tests for dual-PiPER trajectory planning and latency budgeting."""

import math
import unittest

import numpy as np

from scripts import piper_rtc_core as core


class PiperBoundsAndClipTests(unittest.TestCase):
    def test_bounds_and_clip_policy_actions_records_corrections(self):
        low, high = core.default_piper_bounds(gripper_max_m=0.10)
        self.assertEqual((low.shape, high.shape), ((14,), (14,)))
        self.assertAlmostEqual(low[1], 0.0)
        self.assertAlmostEqual(high[5], 2.9670597)
        self.assertAlmostEqual(low[6], 0.0)
        self.assertAlmostEqual(high[6], 0.10)

        actions = np.zeros((4, 14), dtype=np.float64)
        actions[1, 1] = -0.05
        actions[2, 6] = 0.14
        corrections = []
        clipped = core.clip_policy_actions(actions, low, high, corrections=corrections)
        self.assertAlmostEqual(clipped[1, 1], 0.0)
        self.assertAlmostEqual(clipped[2, 6], 0.10)
        self.assertEqual([(c["step_index"], c["dim"]) for c in corrections], [(1, 1), (2, 6)])

        bad = actions.copy()
        bad[0, 0] = np.nan
        with self.assertRaisesRegex(ValueError, "outside bounds"):
            core.clip_policy_actions(bad, low, high)


class PPolyAndQuinticTests(unittest.TestCase):
    def test_quintic_satisfies_boundary_positions_velocities_and_accelerations(self):
        times = np.array([0.0, 0.25, 0.65], dtype=np.float64)
        values = np.array([[0.0, 0.05], [0.22, 0.08], [0.15, 0.01]], dtype=np.float64)
        vels = np.array([[0.1, 0.0], [0.4, -0.05], [0.0, 0.0]], dtype=np.float64)
        accs = np.array([[-0.3, 0.0], [1.2, 0.2], [0.0, 0.0]], dtype=np.float64)
        poly = core.quintic(times, values, vels, accs)

        for idx, t in enumerate(times):
            np.testing.assert_allclose(poly(t), values[idx], atol=1e-12)
            np.testing.assert_allclose(poly(t, 1), vels[idx], atol=1e-12)
            np.testing.assert_allclose(poly(t, 2), accs[idx], atol=1e-12)

        interior = np.array([0.12, 0.25 - 1e-12, 0.25 + 1e-12, 0.51], dtype=np.float64)
        np.testing.assert_allclose(poly(interior[1], 1), poly(interior[2], 1), atol=1e-9)
        np.testing.assert_allclose(poly(interior[1], 2), poly(interior[2], 2), atol=1e-8)

    def test_scalar_range_detects_interior_extrema_and_gripper_brake_clamps(self):
        curve = core.quintic(
            np.array([0.0, 0.1]),
            np.array([[0.095], [0.095]]),
            np.array([[0.25], [0.0]]),
            np.array([[0.0], [0.0]]),
        )
        low, high = core.scalar_range(curve)
        self.assertGreater(high, 0.095)
        self.assertLess(low, 0.096)

        duration, endpoint = core.gripper_brake(
            position=0.085,
            velocity=0.18,
            acceleration=0.5,
            speed_limit=0.25,
            acceleration_limit=2.5,
            max_width=0.10,
        )
        self.assertGreater(duration, 0.0)
        self.assertLessEqual(endpoint, 0.10 + 1e-7)
        self.assertGreaterEqual(endpoint, 0.0)

    def test_axis_brake_at_piper_arm_limits(self):
        low, high = core.default_piper_bounds()
        for dim, direction in ((1, -1), (2, 1), (4, 1), (8, -1), (9, 1)):
            with self.subTest(dim=dim):
                wall = low[dim] if direction < 0 else high[dim]
                position = wall - direction * 1e-4
                velocity, acceleration = direction * 0.01, direction * 0.2
                duration, endpoint = core.axis_brake(position, velocity, acceleration, 1.35, 4.5, low[dim], high[dim])
                self.assertGreater(duration, 0.0)
                curve = core.quintic(
                    np.array([0.0, duration]),
                    np.array([[position], [endpoint]]),
                    np.array([[velocity], [0.0]]),
                    np.array([[acceleration], [0.0]]),
                )
                curve_low, curve_high = core.scalar_range(curve)
                self.assertGreaterEqual(curve_low, low[dim])
                self.assertLessEqual(curve_high, high[dim])
                self.assertLessEqual(core.component_peaks(curve, 1).max(), 1.35 + 1e-7)
                self.assertLessEqual(core.component_peaks(curve, 2).max(), 4.5 + 1e-7)


class ContinuationTests(unittest.TestCase):
    def test_incremental_retiming_preserves_prefix_and_peak_limits(self):
        anchor = np.zeros(14)
        actions = np.zeros((30, 14))
        actions[3:, 0] = np.linspace(0.02, 0.3, 27)
        actions[6:, 6] = 0.09
        bounds = core.default_piper_bounds(gripper_max_m=0.10)
        old = core.Continuation(anchor, anchor, np.zeros_like(actions), bounds=bounds)
        def plan(rate):
            return core.CommittedContinuation(
                old, 0, actions, 3, np.full(30, 1/30), bounds=bounds,
                acceleration=3.0, retime_relaxation=rate,
            )
        for rate in (0, -1, 1.1, np.nan):
            with self.assertRaisesRegex(ValueError, "retime_relaxation"):
                plan(rate)
        new = plan(0.7)
        self.assertFalse(np.array_equal(new.times, plan(1.0).times))
        np.testing.assert_array_equal(new.times[:4], old.times[:4])
        np.testing.assert_array_equal(new.sample(0.05), old.sample(0.05))
        np.testing.assert_allclose(new.derivatives(0.1), old.derivatives(0.1), atol=1e-9)
        curve = new.tail.reference_spline
        self.assertLessEqual(core.component_peaks(curve, 1)[:, 0].max(), 1.35 + 1e-6)
        self.assertLessEqual(core.component_peaks(curve, 2)[:, 0].max(), 3.0 + 1e-6)
        self.assertLessEqual(core.component_peaks(curve, 1)[:, 6].max(), 0.25 + 1e-6)
        self.assertLessEqual(core.component_peaks(curve, 2)[:, 6].max(), 0.75 + 1e-6)

    def test_committed_arm_limit_repair_preserves_c2_and_bounds(self):
        low, high = core.default_piper_bounds()
        axes = (1, 2, 4, 8, 9)
        direction = np.array([-1, 1, 1, -1, 1])
        wall = np.where(direction < 0, low[list(axes)], high[list(axes)])
        pos, vel, acc = np.zeros((3, 14))
        pos[list(axes)] = wall - direction * 1e-4
        vel[list(axes)] = direction * 0.01
        acc[list(axes)] = direction * 0.2
        old = core.Continuation(pos, vel, np.tile(pos, (2, 1)), initial_acceleration=acc, bounds=(low, high))
        locked_duration = 0.001
        actions = np.tile(pos, (4, 1))
        actions[0] = old.sample(locked_duration)
        actions[1:, list(axes)] = wall - direction * np.array([[0.0], [0.005], [0.005]])
        plan = core.CommittedContinuation(
            old, 0.0, actions, locked_steps=1, intervals=np.r_[locked_duration, np.full(3, 1 / 30)], bounds=(low, high)
        )

        self.assertEqual(plan.repaired_axes, axes)
        self.assertEqual(plan.tail.repaired_axes, axes)
        self.assertFalse(plan.gripper_repaired)
        np.testing.assert_array_equal(plan.sample(locked_duration / 2), old.sample(locked_duration / 2))
        np.testing.assert_array_equal(plan.sample(locked_duration), old.sample(locked_duration))
        np.testing.assert_array_equal(plan.derivatives(locked_duration), old.derivatives(locked_duration))
        curve = plan.tail.reference_spline
        ext_low, ext_high = core._quartic_interior_extrema(curve)
        np.testing.assert_array_less(low - 1e-12, ext_low)
        np.testing.assert_array_less(ext_high, high + 1e-12)
        self.assertLessEqual(core.component_peaks(curve, 1).max(), 1.35 + 1e-7)
        self.assertLessEqual(core.component_peaks(curve, 2).max(), 4.5 + 1e-7)

    def test_continuation_rejects_an_unbrakeable_arm_boundary(self):
        pos, vel = np.zeros((2, 14))
        vel[1] = -1.0
        with self.assertRaises(core.ContinuationPlanningError):
            core.Continuation(pos, vel, np.tile(pos, (3, 1)), bounds=core.default_piper_bounds())

    def test_arm_brake_keeps_positive_interval_when_first_action_equals_stop(self):
        low, high = core.default_piper_bounds()
        pos, vel, acc = np.zeros((3, 14))
        pos[1], vel[1], acc[1] = 0.00012282043, -0.01687346234, 0.56416212
        brake_time, brake_pos = core.axis_brake(pos[1], vel[1], acc[1], 1.35, 4.5, low[1], high[1])
        actions = np.zeros((4, 14))
        actions[:, 1] = [brake_pos, 0.00013897248, 0.00015868770, 0.00004904889]
        plan = core.Continuation(
            pos, vel, actions, bounds=(low, high), initial_acceleration=acc,
            intervals=np.array([brake_time, 0.01057815, 0.14812775, 0.12363299]),
        )
        self.assertEqual(plan.repaired_axes, (1,))
        self.assertGreater(brake_time, 0.0)
        self.assertAlmostEqual(plan.times[1] - brake_time, 1e-3)
        self.assertAlmostEqual(plan.sample(brake_time)[1], brake_pos, places=14)
        self.assertAlmostEqual(plan.sample(plan.times[1])[1], brake_pos, places=14)

    def test_continuation_tames_spiky_dec10_style_chunk_within_limits(self):
        low, high = core.default_piper_bounds()
        anchor = np.zeros(14, dtype=np.float64)
        # Reconstruct an extreme velocity/acceleration spike like the Dec 10 logs (~6 rad/s, 82 rad/s^2).
        raw = np.zeros((30, 14), dtype=np.float64)
        raw[0, 0] = 0.0
        raw[1, 0] = 0.20
        raw[2:, 0] = 0.20 + np.linspace(0.0, 0.4, 28)
        raw[:, 6] = np.r_[np.full(5, 0.095), np.full(10, 0.12), np.zeros(15)]

        clipped = core.clip_policy_actions(raw, low, high)
        plan = core.Continuation(
            anchor,
            np.zeros(14, dtype=np.float64),
            clipped,
            policy_hz=30.0,
            velocity=1.35,
            acceleration=4.5,
            gripper_speed=0.25,
            gripper_acceleration=2.5,
            bounds=(low, high),
        )
        self.assertGreater(plan.scale, 1.0)
        grid = np.linspace(0.0, plan.duration, 600)
        samples = np.stack([plan.sample(t) for t in grid])
        derivs = [plan.derivatives(t) for t in grid]
        vels = np.stack([v for v, _ in derivs])
        accs = np.stack([a for _, a in derivs])

        self.assertLessEqual(np.max(np.abs(vels[:, list(core.PIPER_ARM_INDICES)])), 1.35 + 1e-4)
        self.assertLessEqual(np.max(np.abs(accs[:, list(core.PIPER_ARM_INDICES)])), 4.5 + 1e-3)
        self.assertLessEqual(np.max(np.abs(vels[:, list(core.PIPER_GRIPPER_INDICES)])), 0.25 + 1e-4)
        self.assertGreaterEqual(np.min(samples[:, list(core.PIPER_GRIPPER_INDICES)]), -1e-7)
        self.assertLessEqual(np.max(samples[:, list(core.PIPER_GRIPPER_INDICES)]), 0.10 + 1e-7)

    def test_committed_continuation_chaining_preserves_prefix_and_c2_continuity(self):
        low, high = core.default_piper_bounds()
        anchor = np.zeros(14, dtype=np.float64)
        actions0 = np.repeat(np.linspace(0.0, 0.30, 30)[:, None], 14, axis=1)
        actions0[:, 6] = 0.05
        actions0[:, 13] = 0.05
        actions0 = core.clip_policy_actions(actions0, low, high)

        plan0 = core.Continuation(anchor, np.zeros(14), actions0, bounds=(low, high))
        dispatch_cursor = 10
        elapsed1 = plan0.times[dispatch_cursor + 5] - 0.004  # Midway through action 14 (used=5, locked=4)
        done1 = core.consumed_actions(plan0, elapsed1)
        self.assertEqual(done1, 14)

        actions1 = actions0[10:].copy()
        actions1 = np.vstack([actions1, np.repeat(actions1[-1:], 10, axis=0)])
        actions1[9:, 0] += 0.12
        used1 = done1 - dispatch_cursor
        intervals1 = core.remaining_intervals(plan0, elapsed1, dispatch_cursor, len(actions1), 30.0)
        plan1 = core.CommittedContinuation(
            plan0,
            elapsed1,
            actions1[used1:],
            locked_steps=9 - used1,
            intervals=intervals1,
            bounds=(low, high),
        )
        # During the locked prefix, plan1 must match plan0 identically.
        for t_check in (0.01, plan1.locked_duration * 0.5, plan1.locked_duration - 1e-6):
            np.testing.assert_allclose(plan1.sample(t_check), plan0.sample(elapsed1 + t_check), atol=1e-12)
        # Crossing locked_duration must maintain C2 continuity.
        eps = 1e-5
        v_before, a_before = plan1.derivatives(plan1.locked_duration - eps)
        v_after, a_after = plan1.derivatives(plan1.locked_duration + eps)
        np.testing.assert_allclose(v_before, v_after, atol=1e-3)
        np.testing.assert_allclose(a_before, a_after, atol=1e-2)

        # Chain a second CommittedContinuation from plan1 (regression check for nested traversal).
        elapsed2 = plan1.locked_duration + 0.10
        done2 = core.consumed_actions(plan1, elapsed2)
        intervals2 = core.remaining_intervals(plan1, elapsed2, 0, len(actions1[used1:]), 30.0)
        plan2 = core.CommittedContinuation(
            plan1,
            elapsed2,
            actions1[used1 + done2 :],
            locked_steps=0,
            intervals=intervals2,
            bounds=(low, high),
        )
        np.testing.assert_allclose(plan2.sample(0.0), plan1.sample(elapsed2), atol=1e-12)


class LatencyBudgetAndScheduleTests(unittest.TestCase):
    def test_latency_budget_uses_max_of_window_and_evicts_spikes(self):
        budget = core.LatencyBudget(initial_steps=8, size=3)
        self.assertEqual(budget.estimate, 8)
        budget.observe(11)
        self.assertEqual(budget.estimate, 11)
        budget.observe(5)
        self.assertEqual(budget.estimate, 11)
        budget.observe(6)  # Window is now [11, 5, 6]
        self.assertEqual(budget.estimate, 11)
        budget.observe(4)  # Evicts 11 -> [5, 6, 4]
        self.assertEqual(budget.estimate, 6)

    def test_initial_delay_warmup_and_startup_prefix_clamping(self):
        # 260ms max + 20ms prep = 280ms -> 8.4 -> ceil = 9 steps at 30 Hz.
        nominal = core.initial_delay_from_warmup([0.24, 0.26], policy_hz=30.0, preparation_s=0.02)
        self.assertEqual(nominal, 9)
        self.assertEqual(core.default_min_execution_steps(30), 8)
        self.assertEqual(core.default_min_execution_steps(50), 25)
        self.assertEqual(core.startup_prefix_steps(9, 10, 30), 9)
        # Slow warmup > H//2 clamps legal startup prefix while keeping nominal intact.
        self.assertEqual(core.startup_prefix_steps(18, 10, 30), 15)

    def test_prefix_attention_schedules(self):
        for horizon, consumed, delay in ((30, 8, 8), (30, 10, 10), (30, 12, 12), (50, 25, 10)):
            with self.subTest(horizon=horizon, consumed=consumed, delay=delay):
                length = horizon - consumed
                decay = np.arange(length - delay, 0, -1) / (length - delay + 1)
                np.testing.assert_array_equal(
                    core.compute_prefix_weights(delay, length, horizon),
                    np.r_[np.ones(delay), decay * np.expm1(decay) / np.expm1(1), np.zeros(consumed)],
                )
                for schedule, tail in (("linear", decay), ("ones", np.ones_like(decay)), ("zeros", np.zeros_like(decay))):
                    np.testing.assert_array_equal(
                        core.compute_prefix_weights(delay, length, horizon, schedule),
                        np.r_[np.ones(delay), tail, np.zeros(consumed)],
                    )
        np.testing.assert_array_equal(core.compute_prefix_weights(4, 2, 3), [1, 1, 0])

    def test_check_compatibility_rejects_large_arm_jumps_but_allows_grippers(self):
        old_suffix = np.zeros((15, 14), dtype=np.float64)
        new_actions = np.zeros((30, 14), dtype=np.float64)
        new_actions[8, 6] = 0.09  # Gripper jump allowed
        new_actions[8, 0] = math.radians(9.5)
        err = core.check_compatibility(new_actions, old_suffix, check_idx=8, max_joint_error_rad=math.radians(10.0))
        self.assertAlmostEqual(err, math.radians(9.5))

        new_actions[8, 0] = math.radians(10.5)
        with self.assertRaisesRegex(core.IncompatibleContinuation, "exceeds limit=10.00deg"):
            core.check_compatibility(new_actions, old_suffix, check_idx=8, max_joint_error_rad=math.radians(10.0))


if __name__ == "__main__":
    unittest.main()
