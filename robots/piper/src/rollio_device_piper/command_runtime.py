"""Nero-style motion IPC wiring over the existing common arm controller.

Disabled revokes tracking. Operator Park and configured startup/normal exit return Home.
Following entry clears old commands and seeds from live feedback. Hardware ownership
and all trajectory/IK/feedback guards stay in the existing controller/backend.
"""

import contextlib
import json
import math
import sys
import time

from .controllers import create_arm_controller
from .joint_control import _motion_session, _wait_feedback
from .motion import JointLimits, MotionError, _six
from .targets import JointTarget, PoseTarget

DISABLED = 0
COMMAND_FOLLOWING = 3
PARK = 5
HOME_RAD = (0.0,) * 6
MAX_COMMAND_AGE_US = 200_000
MAX_FUTURE_US = 50_000
HOME_HOLD_ACTION_PERIOD_S = 0.02


class _SessionStop:
    """Poll mode/shutdown even during the controller's bounded startup waits."""

    def __init__(self, runtime, expected=COMMAND_FOLLOWING):
        self.runtime = runtime
        self.expected = expected

    def is_set(self):
        self.runtime.poll_events()
        if self.expected == PARK or self.runtime.entry_us is None:
            if not self.runtime.pump.step():
                self.runtime.stop.set()
            elif self.expected == COMMAND_FOLLOWING:
                self.runtime._publish_held_home_target()
        return self.runtime.stop.is_set() or self.runtime.requested_mode != self.expected

    def wait(self, duration):
        self.runtime.stop.wait(duration)
        return self.is_set()


class _LifecycleHomeStop:
    """Keep feedback live while draining teleop during startup or graceful exit."""

    def __init__(self, runtime, *, exiting):
        self.runtime = runtime
        self.exiting = exiting

    def is_set(self):
        runtime = self.runtime
        if runtime.stop.is_set():
            return True
        if not self.exiting and runtime.ipc.shutdown_requested():
            runtime.stop.set()
            return True
        # Mode requests during lifecycle homing must not start a following session.
        runtime.ipc.poll_mode_change()
        runtime.ipc.poll_targets()
        if runtime.config.gripper is not None:
            runtime.ipc.poll_mode_change("gripper")
        if runtime.gripper_stroke is not None:
            runtime.ipc.poll_gripper_target()
        if not runtime.pump.step(ignore_shutdown=self.exiting):
            runtime.stop.set()
        return runtime.stop.is_set()

    def wait(self, duration):
        self.runtime.stop.wait(duration)
        return self.is_set()


class ArmCommandRuntime:
    """Single-threaded coordinator; fake backend/IPC/clock work without CAN."""

    def __init__(
        self,
        config,
        backend,
        ipc,
        limits,
        stop,
        pump,
        *,
        model,
        gripper_stroke=None,
        clock=time.monotonic,
        wall_clock=time.time,
    ):
        self.config, self.backend, self.ipc = config, backend, ipc
        self.limits, self.stop, self.pump = limits, stop, pump
        self.clock, self.wall_clock = clock, wall_clock
        self.controller = create_arm_controller(
            backend,
            mode=config.motion.controller,
            clock=clock,
            frequency_hz=config.arm.control_frequency_hz,
        )
        if config.motion.record_sent_actions and not config.motion.record_home_training_actions:
            self.controller.on_follow_command_sent = lambda joints: self.ipc.publish_sent_joints(
                round(self.wall_clock() * 1_000_000), joints
            )
        self.model = model
        self.requested_mode = (
            COMMAND_FOLLOWING if config.arm.mode == "command-following" else DISABLED
        )
        self.gripper_stroke = gripper_stroke
        self.gripper_requested = bool(config.gripper and config.gripper.mode == "command-following")
        self.gripper_entry_us = None
        self.gripper_active = False
        self._last_sent_width_m = 0.0
        self._held_home_target = None
        self._next_home_hold_action_at = 0.0
        self.entry_us = None
        self.last_stamps = {}
        self.rejected_commands = 0
        self.received_commands = {"joint_position": 0, "end_pose": 0}
        self.last_summary = None
        self.home_summaries = {}
        self.last_warning_at = -float("inf")
        self._reported_mode = None

    def report_mode(self, mode):
        self.ipc.arm_mode = mode
        self.ipc.publish_mode()
        if self._reported_mode != mode:
            label = {0: "Disabled", 3: "CommandFollowing", 5: "Park"}[mode]
            print(
                f"PiPER reported mode: {mode} ({label})",
                file=sys.stderr,
            )
            self._reported_mode = mode

    def poll_events(self):
        if self.ipc.shutdown_requested():
            self.stop.set()
        requested = self.ipc.poll_mode_change()
        if requested is not None:
            if requested not in (DISABLED, COMMAND_FOLLOWING, PARK):
                raise MotionError(
                    f"unsupported PiPER runtime mode {requested}; expected Disabled(0), CommandFollowing(3), or operator Park(5)"
                )
            # Never initiate parking at startup, during takeover, or from idle.
            if requested == PARK and not (
                self._reported_mode in (COMMAND_FOLLOWING, PARK)
                and self.requested_mode in (COMMAND_FOLLOWING, PARK)
                and self.entry_us is not None
            ):
                requested = DISABLED
            if requested != self.requested_mode:
                print(
                    f"PiPER requested mode: {self.requested_mode} -> {requested}", file=sys.stderr
                )
            if requested != COMMAND_FOLLOWING:
                self.gripper_requested = False
            self.requested_mode = requested
        if self.gripper_stroke is not None:
            mode = self.ipc.poll_mode_change("gripper")
            if mode is not None:
                if mode not in (DISABLED, COMMAND_FOLLOWING):
                    raise MotionError(f"unsupported PiPER gripper mode {mode}")
                self.gripper_requested = mode == COMMAND_FOLLOWING
            if (
                self.stop.is_set()
                or self.requested_mode != COMMAND_FOLLOWING
                or not self.gripper_requested
            ):
                self._leave_gripper(record_training=not self.stop.is_set())
                self.ipc.poll_gripper_target()
        elif self.config.gripper is not None:
            # The legacy arm-only motion configuration still drains read-only mode requests.
            self.ipc.poll_mode_change("gripper")

    def _disable_gripper(self, *, record_training=False):
        if self.gripper_active:
            self.backend.disable_gripper()
            self.gripper_active = False
            if record_training and self.config.motion.record_home_training_actions:
                self.ipc.publish_training_gripper(
                    round(self.wall_clock() * 1_000_000), self._last_sent_width_m, False
                )

    def _leave_gripper(self, *, record_training=False):
        self._disable_gripper(record_training=record_training)
        if self.gripper_entry_us is not None:
            self.gripper_entry_us = None
            self._report_gripper_mode(DISABLED)

    def _report_gripper_mode(self, mode):
        self.ipc.gripper_mode = mode
        self.ipc.publish_mode()
        print(f"PiPER gripper reported mode: {mode}", file=sys.stderr)

    def _step_gripper(self):
        if self.gripper_stroke is None or not self.gripper_requested:
            return
        msg = self.ipc.poll_gripper_target()
        if self.gripper_entry_us is None:
            # Discard targets queued before this arm/gripper following session.
            self.gripper_entry_us = round(self.wall_clock() * 1_000_000)
            self._report_gripper_mode(COMMAND_FOLLOWING)
            return
        if self._fresh("parallel_position", msg, self.gripper_entry_us) is None:
            return
        if self.config.motion.gripper_width_and_enable:
            if msg.len != 2 or msg.values[1] not in (0.0, 1.0):
                return
            if msg.values[1] == 0.0:
                self._disable_gripper(record_training=True)
                return
        elif msg.len != 1:
            return
        width = msg.values[0]
        # The coordinator computes width in f32 (70 mm may arrive as 0.0700000003).
        # Compare at the SDK's one-micrometre resolution.
        if not math.isfinite(width) or not 0 <= width < self.gripper_stroke + 0.5e-6:
            return
        self.gripper_active = True
        self.backend.send_gripper_width(width, self.config.motion.gripper_effort_nm)
        if self.config.motion.record_sent_actions:
            timestamp_us = round(self.wall_clock() * 1_000_000)
            self._last_sent_width_m = round(width * 1_000_000) / 1_000_000
            self.ipc.publish_sent_width(timestamp_us, self._last_sent_width_m)
            if self.config.motion.record_home_training_actions:
                self.ipc.publish_training_gripper(timestamp_us, self._last_sent_width_m, True)

    def _record_position_command(self, joints):
        self._held_home_target = None
        timestamp_us = round(self.wall_clock() * 1_000_000)
        self.ipc.publish_sent_joints(timestamp_us, joints)
        self._publish_training_actions(timestamp_us, joints)

    def _publish_training_actions(self, timestamp_us, joints):
        self.ipc.publish_training_actions(
            timestamp_us, joints, self._last_sent_width_m, self.gripper_active
        )

    def _publish_held_home_target(self):
        if self._held_home_target is None or self.stop.is_set():
            return
        now = self.clock()
        if now < self._next_home_hold_action_at:
            return
        state = self.backend.read()
        if not all(state.enabled) or not state.can_joint_mode:
            self._held_home_target = None
            return
        # PiPER retains the last Home target. Emit effective setpoint telemetry
        # while feedback is healthy, without sending a new CAN command.
        self._publish_training_actions(round(self.wall_clock() * 1_000_000), self._held_home_target)
        self._next_home_hold_action_at = now + HOME_HOLD_ACTION_PERIOD_S

    def _fresh(self, kind, msg, entry_us=None):
        if msg is None:
            return None
        now_us = round(self.wall_clock() * 1_000_000)
        stamp = int(msg.timestamp_us)
        if (
            stamp <= 0
            or stamp < (self.entry_us if entry_us is None else entry_us)
            or not -MAX_FUTURE_US <= now_us - stamp <= MAX_COMMAND_AGE_US
            or stamp <= self.last_stamps.get(kind, 0)
        ):
            self.rejected_commands += 1
            if self.clock() - self.last_warning_at >= 1:
                print(
                    "rollio-device-piper: ignored stale/future/replayed IPC target", file=sys.stderr
                )
                self.last_warning_at = self.clock()
            return None
        self.last_stamps[kind] = stamp
        return msg

    def source(self, _feedback):
        if self.entry_us is None:
            # Startup completed, but no CommandFollowing info has been sent.
            # Discard history accumulated both before and during takeover.
            self.ipc.poll_targets()
            self.entry_us = round(self.wall_clock() * 1_000_000)
            self.report_mode(COMMAND_FOLLOWING)
            if not self.pump.step():
                self.stop.set()
            return None
        if not self.pump.step():
            self.stop.set()
            return None
        self._step_gripper()
        joint, pose = self.ipc.poll_targets()
        self.received_commands["joint_position"] += int(joint is not None)
        self.received_commands["end_pose"] += int(pose is not None)
        joint = self._fresh("joint_position", joint)
        pose = self._fresh("end_pose", pose)
        # Same preference as Nero; drain both queues so joint commands cannot
        # reappear on a later tick after a Cartesian command.
        if pose is not None:
            return PoseTarget(tuple(pose.values))
        if joint is not None:
            return JointTarget(tuple(joint.values[:6]) if joint.len == 6 else ())
        return None

    def _finish_hold(self):
        try:
            state = self.backend.read()
            _six(state.positions, "exit feedback")
            if not all(state.enabled) or not state.can_joint_mode:
                raise MotionError("cannot hold after following: motor enable/control mode changed")
            command = self.controller._send_position(
                state.positions, state.positions, self.limits, record=False
            )
        except BaseException as exc:
            try:
                self.backend.request_stop()
            except Exception as stop_exc:
                raise MotionError(
                    f"exit hold failed: {exc}; stop request failed: {stop_exc}"
                ) from exc
            raise MotionError(
                f"exit hold failed: {exc}; stop requested (no automatic reset)"
            ) from exc
        if self.config.motion.record_home_training_actions and not self.stop.is_set():
            self._record_position_command(command)

    def session_summary(self, final_feedback):
        """Snapshot after following, preserving commands BEFORE exit hold."""
        summary = self.controller.diagnostics.describe()
        cache = self.controller.target_cache
        summary["ipc_inputs"] = {
            "polled_latest_messages": dict(self.received_commands),
            "timestamp_rejections": self.rejected_commands,
        }
        summary["target_cache"] = cache.describe() if cache is not None else None
        last = (
            self.controller.diagnostics.samples[-1] if self.controller.diagnostics.samples else None
        )
        summary["last_following_command_rad"] = last["sent_command_rad"] if last else None
        summary["final_feedback_rad"] = tuple(final_feedback)
        summary["final_goal_error_rad"] = (
            tuple(
                goal - measured for goal, measured in zip(cache.goal, final_feedback, strict=True)
            )
            if cache is not None
            else None
        )
        if self.model is not None:
            from .kinematics import pose_error

            pose = self.model.end_effector_pose7(final_feedback)
            summary["final_pose7"] = pose
            if cache is not None and cache.last_ik is not None:
                summary["goal_fk_pose7"] = self.model.end_effector_pose7(cache.goal)
                position, rotation = pose_error(pose, cache.last_request.pose7)
                summary["final_requested_position_error_m"] = position
                summary["final_requested_rotation_error_deg"] = math.degrees(rotation)
        summary["feedback_scope"] = (
            "read on exit from following, before measured-position exit hold"
        )
        return summary

    def run(self):
        try:
            if self.config.motion.home_on_start:
                self._lifecycle_home("startup")
            result = self._run()
            self._leave_gripper()
            if self.config.motion.home_on_exit and not getattr(self.ipc, "fault_shutdown", False):
                # Consume the first orderly signal/shutdown. A subsequent signal
                # still cancels the return through the same session stop event.
                self.stop.clear()
                self._lifecycle_home("shutdown")
            return result
        finally:
            self._leave_gripper()

    def _lifecycle_home(self, reason):
        self.controller.on_position_command_sent = None
        self.report_mode(PARK)
        print(f"PiPER {reason}: returning to Home {HOME_RAD}", file=sys.stderr)
        summary = self.controller.return_home(
            self.limits,
            HOME_RAD,
            _LifecycleHomeStop(self, exiting=reason == "shutdown"),
            takeover=True,
            allow_enable=self.config.motion.allow_enable,
        )
        self.home_summaries[reason] = summary
        self.report_mode(DISABLED)
        print(f"PiPER {reason} Home: " + json.dumps(summary, allow_nan=False), file=sys.stderr)

    def _run(self):
        if self.config.motion.record_home_training_actions:
            self.controller.on_position_command_sent = self._record_position_command
        self.report_mode(DISABLED)
        while not self.stop.is_set():
            self.poll_events()
            if self.stop.is_set():
                break
            if self.requested_mode != COMMAND_FOLLOWING:
                self.ipc.poll_targets()
                if not self.pump.step():
                    self.stop.set()
                    break
                self._publish_held_home_target()
                self.stop.wait(min(0.005, self.pump.wait_s()))
                continue
            self.ipc.poll_targets()
            self.entry_us = None
            self.last_stamps.clear()
            self.received_commands = {"joint_position": 0, "end_pose": 0}
            self.rejected_commands = 0
            self.last_summary = None
            try:
                final_feedback = self.controller.follow_targets(
                    self.limits,
                    self.source,
                    _SessionStop(self),
                    allow_enable=self.config.motion.allow_enable,
                    model=self.model,
                )
                self._finish_hold()
                self.last_summary = self.session_summary(final_feedback)
                if self.requested_mode == PARK and not self.stop.is_set():
                    self.report_mode(PARK)
                    print(
                        "PiPER operator Park: returning to zero Home", file=sys.stderr, flush=True
                    )
                    self.last_summary["parking"] = self.controller.return_home(
                        self.limits, HOME_RAD, _SessionStop(self, PARK)
                    )
                    if self.config.motion.record_home_training_actions:
                        self._held_home_target = self.controller._last_sent_command
                    self.requested_mode = DISABLED
            except BaseException:
                # An IPC publishing failure must not replace the original
                # controller fault (especially an unsuccessful stop request).
                with contextlib.suppress(Exception):
                    self.report_mode(DISABLED)
                raise
            else:
                self.report_mode(DISABLED)
                self.ipc.poll_targets()
            print(
                "PiPER following session: " + json.dumps(self.last_summary, allow_nan=False),
                file=sys.stderr,
            )
        return 0


def run_motion_device(config):
    """Validate saved limits before CAN, then use exactly one watched connection."""
    from .ipc.transport import MotionIpc
    from .kinematics import PiperModel
    from .runtime import StatePump

    print("PiPER startup: loading reviewed report and TCP model", file=sys.stderr, flush=True)
    report = json.loads(config.motion.limits_report.read_text(encoding="utf-8"))
    saved = JointLimits.from_report(report, config.interface)
    gripper_stroke = None
    reported_stroke = None
    if config.motion.gripper_effort_nm is not None:
        reported_stroke = (report.get("gripper") or {}).get("max_stroke_m")
        if reported_stroke not in (0.07, 0.1):
            raise MotionError("gripper control requires reviewed 70 or 100 mm stroke")
        gripper_stroke = config.motion.gripper_max_width_m or reported_stroke
        if gripper_stroke != reported_stroke:
            raise MotionError(
                "configured gripper width differs from reviewed max_range_config; "
                "configure the controller for the installed gripper and inspect it again"
            )
    model = PiperModel(tcp_pose=config.kinematics.tcp_pose)
    print("PiPER startup: opening state/control IPC", file=sys.stderr, flush=True)
    ipc = MotionIpc(config)
    try:
        print(
            f"PiPER startup: connecting {config.interface} and querying live parameters",
            file=sys.stderr,
            flush=True,
        )
        with _motion_session(config.interface, saved, gripper_stroke=gripper_stroke) as (
            backend,
            limits,
            stop,
        ):
            print(
                "PiPER startup: live parameters matched; waiting for feedback",
                file=sys.stderr,
                flush=True,
            )
            _wait_feedback(backend, stop)
            pump = StatePump(
                config,
                backend.piper,
                ipc,
                model=model,
                joint_reader=lambda _piper, max_age_s: backend.read_joint_state(max_age_s),
            )
            runtime = ArmCommandRuntime(
                config, backend, ipc, limits, stop, pump, model=model, gripper_stroke=gripper_stroke
            )
            print(
                f"PiPER motion IPC on {config.interface}: {config.motion.controller}, "
                f"{config.arm.control_frequency_hz:g} Hz; waiting for CommandFollowing",
                file=sys.stderr,
            )
            return runtime.run()
    finally:
        ipc.close()
