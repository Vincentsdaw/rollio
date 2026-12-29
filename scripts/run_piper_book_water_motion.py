#!/usr/bin/env python3
"""Run synchronous book-water policy chunks through guarded PiPER IPC."""

from __future__ import annotations

import argparse
import asyncio
from contextlib import AsyncExitStack
from itertools import count
import json
from pathlib import Path
import time

import numpy as np

from run_piper_book_water_client import CAMERAS, STATE_SOURCES, BookWaterClient, ENDPOINT, FPS, ROLLIO_URL, TASK


FOLLOWING = 3
DISABLED = 0
MAX_STEPS = 30
MAX_FEEDBACK_AGE_S = 0.2
MAX_OBSERVATION_AGE_S = 2.0
ARM_STEP_RAD = 0.025
GRIPPER_STEP_M = 0.003
MAX_CAPTURE_DRIFT_RAD = 0.05
MAX_FIRST_TARGET_GAP_RAD = 0.12
START_POSE_RETRIES = 2
DEFAULT_TRACKING_TOLERANCE_RAD = 0.15
MAX_TRACKING_TOLERANCE_RAD = 0.25


class StopRequested(Exception):
    pass


class StartPoseMismatch(RuntimeError):
    """The new chunk was rejected before sending any of its commands."""


class ArmPorts:
    def __init__(self, node, root: str, side: str, report: Path):
        from rollio_device_piper.ipc.services import open_service
        from rollio_device_piper.ipc.types import DeviceChannelMode, JointVector15, ParallelVector2
        from rollio_device_piper.motion import JointLimits

        self.side = side
        self.services = []
        config = json.loads(report.read_text(encoding="utf-8"))
        self.limits = JointLimits.from_report(config, {"left": "can0", "right": "can1"}[side])
        self.stroke = config["gripper"]["max_stroke_m"]
        if self.stroke not in (0.07, 0.10):
            raise ValueError(f"{side} gripper requires a reviewed 70 mm or 100 mm stroke")

        def service(suffix, payload, kind="state"):
            port = open_service(node, f"{root}/{suffix}", payload, kind=kind)
            self.services.append(port)
            return port

        self.modes = [
            service(f"{part}/control/mode", DeviceChannelMode, "mode").publisher_builder().create()
            for part in ("arm", "gripper")
        ]
        self.mode_infos = [
            service(f"{part}/info/mode", DeviceChannelMode, "mode").subscriber_builder().create()
            for part in ("arm", "gripper")
        ]
        self.reported_modes = [None, None]
        self.joint_commands = service("arm/commands/joint_position", JointVector15).publisher_builder().create()
        self.gripper_commands = service(
            "gripper/commands/parallel_width_and_enable", ParallelVector2
        ).publisher_builder().create()
        self.gripper_actions = service(
            "gripper/actions/parallel_width_and_enable", ParallelVector2
        ).subscriber_builder().create()
        self.joint_state = service("arm/states/joint_position", JointVector15).subscriber_builder().create()
        self.last_feedback = None

    def request_mode(self, mode: int) -> bool:
        from rollio_device_piper.ipc.services import send
        from rollio_device_piper.ipc.types import DeviceChannelMode

        receivers = [send(pub, DeviceChannelMode(mode)) for pub in self.modes]
        return all(count == 1 for count in receivers)

    def in_mode(self, mode: int) -> bool:
        from rollio_device_piper.ipc.transport import drain_latest
        from rollio_device_piper.ipc.types import DeviceChannelMode

        for i, subscriber in enumerate(self.mode_infos):
            response = drain_latest(subscriber, DeviceChannelMode)
            if response is not None:
                self.reported_modes[i] = int(response.value)
        return all(reported == mode for reported in self.reported_modes)

    def feedback(self) -> np.ndarray:
        from rollio_device_piper.ipc.transport import drain_latest
        from rollio_device_piper.ipc.types import JointVector15

        message = drain_latest(self.joint_state, JointVector15)
        if message is not None:
            self.last_feedback = message
        message = self.last_feedback
        if message is None or message.len != 6 or not 0 <= time.time() - message.timestamp_us / 1e6 <= MAX_FEEDBACK_AGE_S:
            raise RuntimeError(f"{self.side} PiPER has no fresh six-joint feedback")
        angles = np.asarray(message.values[:6])
        if not np.isfinite(angles).all():
            raise RuntimeError(f"{self.side} PiPER joint feedback is non-finite")
        return angles

    def send(self, joints: np.ndarray, width: float, enabled: bool) -> None:
        from rollio_device_piper.ipc.services import send
        from rollio_device_piper.ipc.types import JointVector15, ParallelVector2

        stamp = time.time_ns() // 1_000
        jaw = ParallelVector2.from_values(stamp, [width, float(enabled)])
        arm = JointVector15.from_values(stamp, joints.tolist())
        if send(self.gripper_commands, jaw) != 1 or send(self.joint_commands, arm) != 1:
            raise RuntimeError(f"{self.side} PiPER command channel lost its exclusive receiver")

    def gripper_action(self, since_us: int) -> list[float] | None:
        from rollio_device_piper.ipc.transport import drain_latest
        from rollio_device_piper.ipc.types import ParallelVector2

        message = drain_latest(self.gripper_actions, ParallelVector2)
        if message is None or message.len != 2 or message.timestamp_us < since_us:
            return None
        return list(message.values[:2])


def wait_mode(robots: tuple[ArmPorts, ...], mode: int, seconds: float) -> None:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        reports = [robot.in_mode(mode) for robot in robots]
        if all(reports):
            return
        time.sleep(0.01)
    raise RuntimeError(f"PiPER mode {mode} was not acknowledged by both arms and grippers")


async def execute(
    robots, schema, state, actions, captured, steps, cancelled, *,
    tracking_tolerance_rad=DEFAULT_TRACKING_TOLERANCE_RAD, chunk=1,
):
    columns = {name: i for i, name in enumerate(schema.action_names)}
    trajectories = []
    initial = []
    peak_tracking_errors = dict.fromkeys((robot.side for robot in robots), 0.0)
    for robot in robots:
        prefix = f"piper_{robot.side}"
        joints = actions[:steps, [columns[f"{prefix}__arm.joint_position_target.{i}"] for i in range(6)]]
        jaws = actions[:steps, [columns[f"{prefix}__gripper.parallel_width_and_enable.{i}"] for i in range(2)]]
        bounded = np.clip(joints, robot.limits.minimum, robot.limits.maximum)
        offsets = np.abs(bounded - joints)
        if np.any(offsets):
            row, joint = np.unravel_index(offsets.argmax(), offsets.shape)
            print(
                f"{robot.side} joint-limit projection at step {row + 1}, J{joint + 1}: "
                f"{joints[row, joint]:.4f} -> {bounded[row, joint]:.4f} rad",
                flush=True,
            )
        joints = bounded
        live = robot.feedback()
        measured = np.asarray([state[f"{prefix}__arm.joint_position.joint_{i}"] for i in range(6)])
        capture_drift = np.abs(live - measured)
        target_gap = np.abs(live - joints[0])
        drift_joint = int(capture_drift.argmax())
        target_joint = int(target_gap.argmax())
        if capture_drift[drift_joint] > MAX_CAPTURE_DRIFT_RAD or target_gap[target_joint] > MAX_FIRST_TARGET_GAP_RAD:
            raise StartPoseMismatch(
                f"{robot.side} chunk start rejected: capture-to-live J{drift_joint + 1} "
                f"{capture_drift[drift_joint]:.4f} rad (max {MAX_CAPTURE_DRIFT_RAD:.2f}), "
                f"live-to-first-bounded-target J{target_joint + 1} "
                f"{target_gap[target_joint]:.4f} rad (max {MAX_FIRST_TARGET_GAP_RAD:.2f})"
            )
        width = float(np.clip(state[f"{prefix}__gripper.parallel_position.parallel_0"], 0.0, robot.stroke))
        initial.append(live)
        reference = np.clip(live, robot.limits.minimum, robot.limits.maximum)
        trajectories.append((joints, jaws, reference, width))

    start = time.monotonic()
    start_us = time.time_ns() // 1_000
    for i in range(steps):
        if cancelled():
            raise StopRequested()
        now = time.monotonic()
        if now - captured > MAX_OBSERVATION_AGE_S or now > start + (i + 1) / FPS:
            raise RuntimeError("Action deadline expired during the trial")
        commands = []
        for robot, (joints, jaws, previous, width) in zip(robots, trajectories, strict=True):
            if not robot.in_mode(FOLLOWING):
                raise RuntimeError(f"{robot.side} PiPER revoked command-following")
            measured = robot.feedback()
            errors = np.abs(measured - previous)
            joint = int(errors.argmax())
            error = float(errors[joint])
            if error > tracking_tolerance_rad:
                raise RuntimeError(
                    f"Chunk {chunk}, step {i + 1}: {robot.side} PiPER fell behind the trial target "
                    f"at J{joint + 1}: measured {measured[joint]:.4f} rad, reference {previous[joint]:.4f} rad, "
                    f"error {error:.4f} rad (max {tracking_tolerance_rad:.4f} rad)"
                )
            peak_tracking_errors[robot.side] = max(peak_tracking_errors[robot.side], error)
            command = np.clip(
                previous + np.clip(joints[i] - previous, -ARM_STEP_RAD, ARM_STEP_RAD),
                robot.limits.minimum,
                robot.limits.maximum,
            )
            width_target = float(np.clip(jaws[i, 0], 0.0, robot.stroke))
            width += float(np.clip(width_target - width, -GRIPPER_STEP_M, GRIPPER_STEP_M))
            commands.append((joints, jaws, command, width))
        for robot, (_, jaws, command, width) in zip(robots, commands, strict=True):
            robot.send(command, width, bool(jaws[i, 1] >= 0.5))
        trajectories = commands
        await asyncio.sleep(max(0.0, start + (i + 1) / FPS - time.monotonic()))

    await asyncio.sleep(0.1)
    return {
        robot.side: {
            "max_measured_joint_displacement_rad": float(np.max(np.abs(robot.feedback() - before))),
            "max_tracking_error_rad": peak_tracking_errors[robot.side],
            "driver_gripper_action_width_m_and_enable": robot.gripper_action(start_us),
        }
        for robot, before in zip(robots, initial, strict=True)
    }


class RollioObservations:
    """Collect one complete fresh sample without reconnecting the camera decoders."""

    def __init__(self):
        self.states = {}
        self.images = {}

    async def receive(self, robot):
        from rollio_policy_client import ImageInput, RobotInput

        async for item in robot.obs(decode_images=True):
            now = time.monotonic()
            if isinstance(item, RobotInput):
                key = (item.name, item.state_kind)
                names = STATE_SOURCES.get(key)
                if names is not None:
                    if len(item.values) != len(names):
                        raise ValueError(f"Rollio source {key} did not provide {len(names)} values")
                    self.states[key] = (now, dict(zip(names, item.values, strict=True)))
            elif isinstance(item, ImageInput) and item.name in CAMERAS:
                if item.decode_error:
                    raise RuntimeError(f"Rollio camera {item.name} failed to decode: {item.decode_error}")
                if item.rgb_frame is not None:
                    self.images[item.name] = (now, item.rgb_frame)
        raise ConnectionError("Rollio observation stream closed")

    async def capture(self, after: float, consumer, cancelled):
        deadline = time.monotonic() + 14.0
        while time.monotonic() < deadline:
            if cancelled():
                raise StopRequested()
            if consumer.done():
                consumer.result()
            if self.states.keys() == STATE_SOURCES.keys() and self.images.keys() == CAMERAS.keys():
                captured = min(stamp for stamp, _ in (*self.states.values(), *self.images.values()))
                if captured >= after and time.monotonic() - captured <= MAX_FEEDBACK_AGE_S:
                    state = {key: value for _, values in self.states.values() for key, value in values.items()}
                    images = {CAMERAS[name]: image for name, (_, image) in self.images.items()}
                    return state, images, captured
            await asyncio.sleep(0.005)
        raise TimeoutError("Timed out waiting for new dual-PiPER state and all three cameras")


def save_preview(path: Path, images: dict[str, np.ndarray]) -> None:
    from PIL import Image

    for name, key in CAMERAS.items():
        camera = name.split("/")[0]
        temp = path / f".{camera}.jpg"
        Image.fromarray(images[key]).save(temp, quality=85)
        temp.replace(path / f"{camera}.jpg")


async def run_sync(args, client, robots, cancelled):
    from lerobot.remote_inference.client import RequestCancelled
    from rollio_policy_client import Client

    async with AsyncExitStack() as cleanup:
        connection = await Client.connect("websocket", url=args.rollio_url)
        cleanup.push_async_callback(connection.close)
        observations = RollioObservations()
        consumer = asyncio.create_task(observations.receive(connection))
        after = time.monotonic()
        try:
            chunks = range(1, args.chunks + 1) if args.chunks else count(1)
            for chunk in chunks:
                for retry in range(START_POSE_RETRIES + 1):
                    state, images, captured = await observations.capture(after, consumer, cancelled)
                    if args.preview_dir is not None:
                        await asyncio.to_thread(save_preview, args.preview_dir, images)
                    started = time.monotonic()
                    try:
                        actions = await asyncio.to_thread(
                            client.infer, state, images, args.task, capture_time=captured, cancelled=cancelled
                        )
                    except RequestCancelled:
                        if cancelled():
                            raise StopRequested() from None
                        raise
                    elapsed_ms = round((time.monotonic() - started) * 1000, 1)
                    try:
                        result = await execute(
                            robots, client.schema, state, actions, captured, args.steps, cancelled,
                            tracking_tolerance_rad=args.tracking_tolerance_rad, chunk=chunk,
                        )
                    except StartPoseMismatch as exc:
                        after = time.monotonic()
                        if retry == START_POSE_RETRIES:
                            raise StartPoseMismatch(
                                f"Chunk {chunk} rejected after {retry + 1} fresh predictions. {exc}"
                            ) from None
                        print(
                            f"Chunk {chunk}: {exc}. Capturing again ({retry + 1}/{START_POSE_RETRIES}).",
                            flush=True,
                        )
                    else:
                        break
                print(json.dumps({
                    "chunk": chunk, "steps": args.steps, "inference_ms": elapsed_ms,
                    "start_pose_retries": retry, "feedback": result,
                }), flush=True)
                after = time.monotonic()
        finally:
            consumer.cancel()
            await asyncio.gather(consumer, return_exceptions=True)


def main() -> None:
    from rollio_device_piper.ipc.services import create_node

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server-yaml", required=True, type=Path)
    parser.add_argument("--endpoint", default=ENDPOINT)
    parser.add_argument("--rollio-url", default=ROLLIO_URL)
    parser.add_argument("--task", default=TASK)
    parser.add_argument("--expected-artifact")
    parser.add_argument("--left-root", required=True)
    parser.add_argument("--right-root", required=True)
    parser.add_argument("--left-report", required=True, type=Path)
    parser.add_argument("--right-report", required=True, type=Path)
    parser.add_argument("--steps", default=8, type=int, choices=range(1, MAX_STEPS + 1))
    parser.add_argument("--chunks", default=1, type=int, help="Number of chunks (0 runs until stopped or a fault)")
    parser.add_argument(
        "--tracking-tolerance-rad", type=float, default=DEFAULT_TRACKING_TOLERANCE_RAD,
        help=f"Maximum measured joint error relative to the previous command (default: %(default)s rad, "
             f"maximum: {MAX_TRACKING_TOLERANCE_RAD:g} rad)",
    )
    parser.add_argument("--stop-file", type=Path)
    parser.add_argument("--preview-dir", type=Path)
    args = parser.parse_args()
    if args.left_root == args.right_root:
        parser.error("PiPER arms must use distinct IPC bus roots")
    if args.chunks < 0:
        parser.error("--chunks must be non-negative")
    if not 0 < args.tracking_tolerance_rad <= MAX_TRACKING_TOLERANCE_RAD:
        parser.error(f"--tracking-tolerance-rad must be in (0, {MAX_TRACKING_TOLERANCE_RAD:g}]")
    if args.preview_dir is not None:
        args.preview_dir.mkdir(parents=True, exist_ok=True)

    def cancelled() -> bool:
        return args.stop_file is not None and args.stop_file.exists()

    node = create_node()
    robots = (
        ArmPorts(node, args.left_root, "left", args.left_report),
        ArmPorts(node, args.right_root, "right", args.right_report),
    )
    with BookWaterClient.connect(
        args.server_yaml, args.endpoint, expected_artifact=args.expected_artifact
    ) as client:
        wait_mode(robots, DISABLED, 5.0)
        for robot in robots:
            robot.feedback()
        try:
            if cancelled():
                raise StopRequested()
            receivers = [robot.request_mode(FOLLOWING) for robot in robots]
            if not all(receivers):
                raise RuntimeError("Expected exactly one mode receiver per PiPER channel")
            wait_mode(robots, FOLLOWING, 8.0)
            print(
                f"PiPER command-following acknowledged. Synchronous mode, {args.steps} steps per chunk. "
                f"Tracking tolerance: {args.tracking_tolerance_rad:g} rad.",
                flush=True,
            )
            asyncio.run(run_sync(args, client, robots, cancelled))
        except StopRequested:
            print("Stopped by operator signal.", flush=True)
        finally:
            for robot in robots:
                robot.request_mode(DISABLED)
            wait_mode(robots, DISABLED, 4.0)


if __name__ == "__main__":
    main()
