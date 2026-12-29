"""Opt-in, left-arm return to a measured cup grasp for PiPER water RTC.

All positions are in the left base frame, metres. No device access. This is a
local path check, not an observation of the table, cup or other obstacles.
"""

from __future__ import annotations

import json
import math
from collections import deque
from pathlib import Path

import numpy as np


class WaterPlacement:
    """Capture once before lift, align above that pose, then constrain policy Z motion."""

    # For this fixture only. At 30 Hz the previous successful lifts cleared
    # 10 mm in <=67 ticks and 50 mm in <=113 ticks. Stay fail-closed at low Z.
    LOW_Z = .010
    LOW_XY_LIMIT = .035
    CLEAR_TICKS = 90
    LIFT_TICKS = 180

    def __init__(self, event):
        from rollio_device_piper.kinematics import PiperModel
        from rollio_device_piper.motion import JointLimits

        report = Path(__file__).resolve().parents[1] / "robots/piper/device-info-left.json"
        self.limits = JointLimits.from_report(json.loads(report.read_text()), "can0")
        self.model = PiperModel()
        self.event = event
        self.samples = deque(maxlen=3)
        self.grasp = None
        self.grasp_q = None
        self.capture_start = None
        self.grasp_tick = None
        self.tick = 0
        self.last_us = 0
        self.fresh = False
        self.lifted = False
        self.bottle_ticks = 0
        self.stage = "watch"
        self.aligned_ticks = 0
        self.ready = False
        self.plan = None
        self.at_rest = deque(maxlen=3)
        self.release_q = None
        self.release_retries = 0
        self.next_release_retry = 0
        self.release_rest = deque(maxlen=5)
        self.previous = None
        self.brake = deque()
        self.step_index = 0
        self.deadline = 0

    def pose(self, row):
        return np.asarray(self.model.end_effector_pose7(row[:6].tolist()))

    def _angle(self, pose):
        from rollio_device_piper.kinematics import pose_error

        return pose_error(pose, self.grasp)[1]

    def _capture(self, tick, state, pose):
        if self.capture_start is None:
            self.capture_start = (tick, pose)
        if abs(pose[2] - self.capture_start[1][2]) > .006:
            raise RuntimeError("Water placement: cup moved before a stable grasp was recorded")
        self._check_lift(pose, "feedback")
        if not .060 <= state[6] <= .078:
            self.samples.clear()
            return
        self.samples.append((state.copy(), pose))
        if len(self.samples) < 3:
            return
        poses = np.array([x[1][:3] for x in self.samples])
        widths = [x[0][6] for x in self.samples]
        if np.ptp(widths) > .0005 or np.max(np.ptp(poses, axis=0)) > .002:
            return
        # Keep an actual measured joint/pose pair, nearest the median position.
        mid = np.argmin(np.linalg.norm(poses - np.median(poses, axis=0), axis=1))
        row, self.grasp = self.samples[mid]
        # This fixture's 50 demonstrations span 31-62 mm with the 133 mm TCP.
        # An anchor recorded after lift would authorize opening above the pad.
        if not .025 <= self.grasp[2] <= .070:
            raise RuntimeError(f"Water placement: grasp height {self.grasp[2]*1000:.1f} mm outside 25-70 mm")
        self.grasp_q = self.limits.check(row[:6].tolist(), "water grasp")
        self.grasp_tick = tick
        self.event("water_grasp_memory", tick=tick, pose=self.grasp.tolist(),
                   joints=self.grasp_q, width_m=float(row[6]), flush=True)

    def _check_lift(self, pose, source):
        """Check both feedback and each outgoing C2 sample before publication."""
        if self.lifted or self.capture_start is None:
            return
        start, ref = (self.capture_start if self.grasp is None else (self.grasp_tick, self.grasp))
        elapsed = self.tick - start
        dz = pose[2] - ref[2]
        xy = np.linalg.norm(pose[:2] - ref[:2])
        reason = None
        if dz < self.LOW_Z and xy > self.LOW_XY_LIMIT:
            reason = "low lateral travel"
        elif self.grasp is None and elapsed >= self.CLEAR_TICKS:
            reason = "unstable grasp"
        elif source == "feedback" and self.grasp is not None and (
            (elapsed >= self.CLEAR_TICKS and dz < self.LOW_Z)
            or (elapsed >= self.LIFT_TICKS and dz < .050)
        ):
            reason = "insufficient lift"
        if reason:
            self.event("water_lift_stop", tick=self.tick, source=source, reason=reason,
                       elapsed_ticks=elapsed, dz_mm=float(dz * 1000), xy_mm=float(xy * 1000), flush=True)
            raise RuntimeError(f"Water lift: {reason} ({source}, Z={dz*1000:.1f} mm, "
                               f"XY={xy*1000:.1f} mm), stopping targets")

    def observe(self, tick, phase, state, prev, robot_us):
        """Called before the scheduler can consume an old reply or publish a target."""
        self.tick = tick
        if self.stage == "released":
            return
        if phase == "both_released":
            if not self.ready:
                raise RuntimeError("Water placement: unexpected cup release before alignment")
            pose = self.pose(state)
            distance = np.linalg.norm(pose[:2] - self.grasp[:2])
            self.event("water_place_released", tick=tick, pose=pose.tolist(), angle_deg=math.degrees(self._angle(pose)),
                       error_mm=float(distance * 1000), flush=True)
            self.stage = "released"
            return
        if self.deadline and tick >= self.deadline:
            stage = "waiting for release" if self.ready else self.stage
            raise TimeoutError(f"Water placement timed out during {stage}, stopping targets")
        if self.stage != "watch" and (phase != "bottle_released" or state[13] < .085):
            raise RuntimeError("Water placement: lost bottle release feedback")
        delta = prev - self.previous if self.previous is not None else np.zeros(14)
        self.previous = prev
        self.fresh = min(robot_us) > self.last_us
        if not self.fresh:
            return
        self.last_us = max(robot_us)
        if phase == "ready":
            if self.lifted:
                raise RuntimeError("Water placement: lost grasp before placement")
            self.grasp = self.grasp_q = self.capture_start = self.grasp_tick = None
            self.lifted = False
            self.samples.clear()
            return
        pose = self.pose(state)
        if self.grasp is None:
            if phase != "cup_held":
                raise RuntimeError("Water placement: no reliable grasp reference")
            self._capture(tick, state, pose)
            return
        dz = pose[2] - self.grasp[2]
        distance = np.linalg.norm(pose[:2] - self.grasp[:2])
        if self.lifted and not self.ready and not .060 <= state[6] <= .082:
            raise RuntimeError("Water placement: unexpected cup grip width before alignment")
        if phase != "bottle_released":
            self.bottle_ticks = 0
            self._check_lift(pose, "feedback")
            self.lifted |= bool(dz >= .050)
            return
        if self.stage == "watch":
            self.bottle_ticks = self.bottle_ticks + 1 if state[13] >= .090 and prev[13] >= .090 else 0
            if dz < .030 or prev[6] > .070:
                raise RuntimeError("Water placement: too low or opening before a valid approach")
            if self.bottle_ticks < 10 or dz > .045 or distance > .110:
                return
            if not self.lifted:
                raise RuntimeError("Water placement: missing lift after grasp")
            self._plan(tick, self._stop_target(prev, delta))
            return
        if self.stage == "align":
            if dz < .020:
                raise RuntimeError("Water placement: insufficient clearance during XY correction")
            if np.linalg.norm(pose[:3] - self.pose(prev)[:3]) > .025:
                raise RuntimeError("Water placement: lost TCP tracking during XY correction")
            if self.brake:
                return
            if not self.step_index:
                self.at_rest.append(pose[:3])
                if (len(self.at_rest) < 3 or np.max(np.ptp(self.at_rest, axis=0)) > .002
                        or np.linalg.norm(pose[:3] - self.start_xyz) > .015):
                    self.fresh = False
                    return
            if self.step_index >= len(self.plan):
                close = (distance <= .012 and abs(pose[2] - self.levels[-1]) <= .010
                         and self._angle(pose) <= math.radians(6))
                self.aligned_ticks = self.aligned_ticks + 1 if close else 0
                if self.aligned_ticks >= 3:
                    self.stage = "descend"
                    self.aligned_ticks = 0
                    self.deadline = tick + 30 * 30
                    self.event("water_xy_aligned", tick=tick, pose=pose.tolist(),
                               error_mm=float(distance * 1000), flush=True)
            return
        angle = self._angle(pose)
        if distance > .020 or dz < -.015 or angle > math.radians(9):
            raise RuntimeError("Water placement: measured TCP left the descent corridor")
        if not self.ready:
            at_goal = (distance <= .012 and abs(dz) <= .009 and angle <= math.radians(6)
                       and abs(self.pose(prev)[2] - self.grasp[2]) <= .009
                       and np.max(np.abs(delta[:6])) * 30**2 <= .45)
            self.aligned_ticks = self.aligned_ticks + 1 if at_goal else 0
            if self.aligned_ticks >= 3:
                self.ready = True
                self.release_q = prev[:6].copy()
                self.deadline = tick + 30 * 30
                self.next_release_retry = tick + 90
                self.event("water_place_ready", tick=tick, pose=pose.tolist(), angle_deg=math.degrees(angle),
                           error_mm=float(distance * 1000), flush=True)
        elif distance > .015 or abs(dz) > .015 or angle > math.radians(7):
            raise RuntimeError("Water placement: lost alignment during release")
        elif (distance <= .012 and abs(dz) <= .009 and angle <= math.radians(6)
              and .060 <= state[6] <= .082 and prev[6] <= .060 and state[13] >= .090):
            self.release_rest.append((*pose[:3], state[6], prev[6]))
        else:
            self.release_rest.clear()

    @property
    def waiting_release(self):
        return self.stage == "descend" and self.ready

    def retry_release(self):
        """Permit two fresh observations at rest, never extending the release deadline."""
        if (not self.waiting_release or not self.fresh or self.release_retries >= 2
                or self.tick < self.next_release_retry or len(self.release_rest) < self.release_rest.maxlen):
            return False
        span = np.ptp(self.release_rest, axis=0)
        if np.max(span[:3]) > .002 or span[3] > .0005 or span[4] > .002:
            return False
        self.release_rest.clear()
        self.release_retries += 1
        self.next_release_retry = self.tick + 90
        return True

    def _stop_target(self, prev, delta):
        """Brake over at most five ticks under the incoming C2 limit (3 rad/s²)."""
        from piper_rtc_core import default_piper_bounds

        low, high = default_piper_bounds()
        delta = delta.copy()
        delta[[6, 13]] = 0
        if not np.isfinite(delta).all() or np.max(np.abs(delta)) * 30 > .40:
            raise RuntimeError("Water placement: approach too fast to stop locally")
        target = prev
        for _ in range(5):
            if not np.any(delta):
                break
            delta = np.sign(delta) * np.maximum(0, np.abs(delta) - 2.9 / 30**2)
            target = target + delta
            if (np.any(target < low - 1e-7) or np.any(target > high + 1e-7)
                    or self.pose(target)[2] < self.grasp[2] + .025):
                raise RuntimeError("Water placement: braking outside approach bounds")
            self.brake.append(target)
        return target

    def _plan(self, tick, prev):
        from rollio_device_piper.ik import solve
        from rollio_device_piper.motion import JointTrajectory

        start = self.pose(prev)
        self.start_xyz = start[:3]
        delta_z = start[2] - self.grasp[2]
        distance = np.linalg.norm(start[:2] - self.grasp[:2])
        if not .030 <= delta_z <= .070 or distance > .120 or self._angle(start) > math.radians(30):
            raise RuntimeError("Water placement: approach outside local correction bounds")
        # Precompute a vertical line at the original orientation. Never accept
        # a partial IK solution or command the arm below the captured height.
        self.levels = np.linspace(self.grasp[2], start[2], 9)
        joints = [self.grasp_q]
        for z in self.levels[1:]:
            goal = self.grasp.copy()
            goal[2] = z
            result = solve(self.model, goal.tolist(), q0=joints[-1], limits=self.limits, max_iter=12)
            if not result.converged or np.max(np.abs(np.subtract(result.positions_rad, joints[-1]))) > .10:
                raise RuntimeError("Water placement: unreachable or discontinuous vertical IK")
            joints.append(result.positions_rad)
        self.vertical = np.asarray(joints)
        delta = np.max(np.abs(self.vertical[-1] - prev[:6]))
        if delta > .60:
            raise RuntimeError("Water placement: excessive joint excursion to hover")
        # Quintic from rest to rest. Leave room under the device acceleration
        # limits and cap the horizontal approach speed before sampling at 30 Hz.
        duration = max(1.0, distance * 1.875 / .060, math.sqrt(6 * delta / .43), 1.875 * delta / .45)
        path = JointTrajectory.plan(self.limits, prev[:6].tolist(), joints[-1], duration)
        self.plan = np.array([path.sample(i / 30) for i in range(math.ceil(30 * duration) + 1)])
        xyz = np.array([self.pose(row)[:3] for row in self.plan])
        offset = self.grasp[:2] - start[:2]
        along = np.clip((xyz[:, :2] - start[:2]) @ offset / max(distance**2, 1e-12), 0, 1)
        cross_track = xyz[:, :2] - start[:2] - along[:, None] * offset
        if (np.min(xyz[:, 2]) < self.grasp[2] + .025
                or np.max(np.abs(xyz[:, 2] - start[2])) > .012
                or np.max(np.linalg.norm(cross_track, axis=1)) > .010
                or np.max(np.linalg.norm(xyz[:, :2] - self.grasp[:2], axis=1)) > distance + .005
                or np.max(np.linalg.norm(np.diff(xyz, axis=0), axis=1)) * 30 > .080):
            raise RuntimeError("Water placement: correction would leave the approach corridor")
        self.stage = "align"
        self.fresh = bool(self.brake)
        self.step_index = self.aligned_ticks = 0
        self.deadline = tick + len(self.plan) + 90
        self.held = prev.copy()
        self.event("water_xy_plan", tick=tick, start=start.tolist(), goal=self.grasp.tolist(),
                   distance_mm=float(distance * 1000), steps=len(self.plan), flush=True)

    def advance(self, lagging):
        """Pause all other channels while carrying the cup over its original location."""
        if lagging or not self.fresh:
            return self.previous.copy()
        if self.brake:
            return self.brake.popleft().copy()
        cmd = self.held.copy()
        cmd[:6] = self.plan[min(len(self.plan) - 1, self.step_index)]
        self.step_index = min(self.step_index + 1, len(self.plan))
        return cmd

    def constrain(self, actions):
        """Retain policy height intent. Apply before C2 construction and RTC dispatch."""
        if self.stage != "descend":
            return
        # Keep the right side at the post-bottle hold. Its withdrawal must
        # not retime or interfere with a short left opening prediction.
        actions[:, 7:] = self.held[7:]
        if self.ready:
            actions[:, :6] = self.release_q
            return
        z = [self.pose(row)[2] for row in actions]
        for j in range(6):
            actions[:, j] = np.interp(z, self.levels, self.vertical[:, j])
        actions[:, 6] = self.held[6]

    def check_command(self, cmd):
        """Check the actual C2 sample, including any inherited prefix."""
        if self.stage == "watch" and not self.lifted and self.capture_start is not None:
            self._check_lift(self.pose(cmd), "command")
        if self.stage == "watch" and self.lifted and cmd[6] > .070:
            raise RuntimeError("Water placement: opening before a valid approach")
        if self.stage != "descend":
            return
        pose = self.pose(cmd)
        if (np.linalg.norm(pose[:2] - self.grasp[:2]) > .003
                or not self.levels[0] - .001 <= pose[2] <= self.levels[-1] + .001
                or np.max(np.abs(cmd[7:] - self.held[7:])) > .0001
                or (self.ready and np.max(np.abs(cmd[:6] - self.release_q)) > .0001)
                or (not self.ready and cmd[6] > self.held[6] + .0001)):
            raise RuntimeError("Water placement: unsafe descent sample, stopping targets")
