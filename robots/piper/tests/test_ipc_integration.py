import importlib.util
import json
import math
import os
import signal
import subprocess
import sys
import time
import unittest
import uuid
from pathlib import Path

from rollio_device_piper.ipc.services import create_node, open_service, state_topic

PACKAGE = Path(__file__).resolve().parents[1]


@unittest.skipUnless(importlib.util.find_spec("iceoryx2"), "requires iceoryx2==0.9.1")
class CrossProcessTests(unittest.TestCase):
    def test_one_shot_mode_helper_without_receiver_reports_failure(self):
        result = subprocess.run(
            [
                sys.executable,
                str(PACKAGE / "examples/send_arm_command.py"),
                "--bus-root",
                f"piper-no-receiver-{uuid.uuid4().hex}",
                "--mode",
                "command-following",
                "--execute",
            ],
            env=dict(os.environ, PYTHONPATH=str(PACKAGE / "src")),
            capture_output=True,
            text=True,
            timeout=5,
        )
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertIn("no IPC subscriber", result.stderr)
        self.assertEqual(result.stdout, "")

    @unittest.skipUnless(importlib.util.find_spec("pinocchio"), "IK requires Pinocchio")
    def test_motion_runtime_consumes_nero_commands_and_mode_services_without_can(self):
        from rollio_device_piper.ipc.services import command_topic, send
        from test_ik import REFERENCE_Q

        source = PACKAGE.parent / "nero/src/rollio_device_nero/ipc/types.py"
        spec = importlib.util.spec_from_file_location("nero_motion_wire_reference", source)
        reference = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(reference)
        bus_root = f"piper-command-test-{uuid.uuid4().hex}"
        node = create_node()
        state_service = open_service(
            node, state_topic(bus_root, "arm", "joint_position"), reference.JointVector15
        )
        state = state_service.subscriber_builder().create()
        mode_info_service = open_service(
            node, f"{bus_root}/arm/info/mode", reference.DeviceChannelMode, kind="mode"
        )
        mode_info = mode_info_service.subscriber_builder().create()
        joint_service = open_service(
            node, command_topic(bus_root, "joint_position"), reference.JointVector15
        )
        joint_pub = joint_service.publisher_builder().create()
        pose_service = open_service(node, command_topic(bus_root, "end_pose"), reference.Pose7)
        pose_pub = pose_service.publisher_builder().create()
        grip_topic = f"{bus_root}/gripper"
        grip_mode_svc = open_service(
            node, f"{grip_topic}/control/mode", reference.DeviceChannelMode, kind="mode"
        )
        grip_mode_pub = grip_mode_svc.publisher_builder().create()
        grip_info_svc = open_service(
            node, f"{grip_topic}/info/mode", reference.DeviceChannelMode, kind="mode"
        )
        grip_info = grip_info_svc.subscriber_builder().create()
        width_svc = open_service(
            node, f"{grip_topic}/commands/parallel_position", reference.ParallelVector2
        )
        width_pub = width_svc.publisher_builder().create()
        feedback_svc = open_service(
            node, f"{grip_topic}/states/parallel_position", reference.ParallelVector2
        )
        feedback = feedback_svc.subscriber_builder().create()
        sent_joints_svc = open_service(
            node, f"{bus_root}/arm/actions/joint_position_sent", reference.JointVector15
        )
        sent_joints = sent_joints_svc.subscriber_builder().create()
        sent_width_svc = open_service(
            node, f"{grip_topic}/actions/parallel_position_sent", reference.ParallelVector2
        )
        sent_width = sent_width_svc.subscriber_builder().create()
        training_joints_svc = open_service(
            node, f"{bus_root}/arm/actions/joint_position_target", reference.JointVector15
        )
        training_joints = training_joints_svc.subscriber_builder().create()
        training_gripper_svc = open_service(
            node, f"{grip_topic}/actions/parallel_width_and_enable", reference.ParallelVector2
        )
        training_gripper = training_gripper_svc.subscriber_builder().create()
        inline = f'''driver="piper"
id="can0"
interface="can0"
bus_root="{bus_root}"
[motion]
enabled=true
limits_report="/unused/offline-test-report.json"
record_sent_actions=true
record_home_training_actions=true
gripper_effort_nm=1.0
gripper_max_width_m=0.1
[[channels]]
channel_type="arm"
mode="disabled"
publish_states=["joint_position", "end_effector_pose"]
[[channels]]
channel_type="gripper"
mode="disabled"
publish_states=["parallel_position"]
control_frequency_hz=200.0
'''
        process = subprocess.Popen(
            [sys.executable, str(PACKAGE / "tests/_fake_command_runtime.py"), inline],
            env=dict(os.environ, PYTHONPATH=str(PACKAGE / "src")),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )

        def wait_until(predicate, timeout=5):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if predicate():
                    return
                if process.poll() is not None:
                    self.fail(process.communicate()[1])
                time.sleep(0.005)
            self.fail("timed out waiting for motion IPC state")

        def mode_seen(value, subscriber=mode_info):
            while (sample := subscriber.receive()) is not None:
                if sample.payload().contents.value == value:
                    return True
            return False

        latest = None

        def read_state():
            nonlocal latest
            while (sample := state.receive()) is not None:
                msg = sample.payload().contents
                self.assertEqual(msg.len, 6)
                latest = tuple(msg.values[:6])
            return latest

        def joint_message(values):
            msg = reference.JointVector15()
            msg.timestamp_us, msg.len = round(time.time() * 1e6), len(values)
            msg.values[: len(values)] = values
            return msg

        try:
            wait_until(lambda: mode_seen(0))
            wait_until(lambda: read_state() is not None)
            self.assertLess(math.dist(latest, REFERENCE_Q), 1e-5)
            # Queue a historical command before entry: the new session must discard it.
            old = list(REFERENCE_Q)
            old[5] += 0.05
            send(joint_pub, joint_message(old))
            send(width_pub, reference.ParallelVector2.from_values(round(time.time() * 1e6), [0.01]))
            send(grip_mode_pub, reference.DeviceChannelMode(3))
            mode_helper = subprocess.run(
                [
                    sys.executable,
                    str(PACKAGE / "examples/send_arm_command.py"),
                    "--bus-root",
                    bus_root,
                    "--mode",
                    "command-following",
                    "--execute",
                ],
                env=dict(os.environ, PYTHONPATH=str(PACKAGE / "src")),
                capture_output=True,
                text=True,
                timeout=5,
            )
            self.assertEqual(mode_helper.returncode, 0, mode_helper.stderr)
            self.assertTrue(json.loads(mode_helper.stdout)["mode_observed"])
            self.assertEqual(json.loads(mode_helper.stdout)["observed_mode"], 3)
            wait_until(lambda: mode_seen(3))
            wait_until(lambda: mode_seen(3, grip_info))

            def width_seen(width):
                while (sample := feedback.receive()) is not None:
                    if abs(sample.payload().contents.values[0] - width) < 1e-8:
                        return True
                return False

            def training_width_seen(width, enabled):
                while (sample := training_gripper.receive()) is not None:
                    msg = sample.payload().contents
                    if msg.len == 2 and tuple(msg.values) == (width, enabled):
                        return msg.timestamp_us > 0
                return False

            for width in (0.10000000149, 0.05, 0.0):
                send(
                    width_pub,
                    reference.ParallelVector2.from_values(round(time.time() * 1e6), [width]),
                )
                wait_until(lambda width=width: width_seen(width))
                recorded = sent_width.receive()
                self.assertIsNotNone(recorded)
                self.assertEqual(recorded.payload().contents.values[0], round(width, 6))
                wait_until(lambda width=width: training_width_seen(round(width, 6), 1.0))
            read_state()
            self.assertLess(math.dist(latest, REFERENCE_Q), 1e-5)
            goal = list(REFERENCE_Q)
            goal[5] += 0.01
            helper = subprocess.run(
                [
                    sys.executable,
                    str(PACKAGE / "examples/send_arm_command.py"),
                    "--bus-root",
                    bus_root,
                    "--offset-deg",
                    "0",
                    "0",
                    "0",
                    "0",
                    "0",
                    str(math.degrees(0.01)),
                    "--execute",
                ],
                env=dict(os.environ, PYTHONPATH=str(PACKAGE / "src")),
                capture_output=True,
                text=True,
                timeout=5,
            )
            self.assertEqual(helper.returncode, 0, helper.stderr)
            self.assertTrue(json.loads(helper.stdout)["published"])
            wait_until(lambda: read_state() is not None and abs(latest[5] - goal[5]) < 0.0003)
            def goal_seen(subscriber):
                while (sample := subscriber.receive()) is not None:
                    msg = sample.payload().contents
                    if msg.len == 6 and math.dist(msg.values[:6], goal) < 0.0003:
                        return msg.timestamp_us > 0
                return False

            wait_until(lambda: goal_seen(sent_joints))
            wait_until(lambda: goal_seen(training_joints))
            # Same production IK/cache receives an independently defined Nero Pose7.
            from rollio_device_piper.kinematics import PiperModel

            model = PiperModel()
            pose = model.end_effector_pose7(latest)
            pose[2] += 0.001
            message = reference.Pose7()
            message.timestamp_us = round(time.time() * 1e6)
            message.values[:] = pose
            send(pose_pub, message)
            wait_until(
                lambda: (
                    read_state() is not None
                    and math.dist(model.end_effector_pose7(latest)[:3], pose[:3]) < 0.0001
                )
            )
            disabled_helper = subprocess.run(
                [
                    sys.executable,
                    str(PACKAGE / "examples/send_arm_command.py"),
                    "--bus-root",
                    bus_root,
                    "--mode",
                    "disabled",
                    "--execute",
                ],
                env=dict(os.environ, PYTHONPATH=str(PACKAGE / "src")),
                capture_output=True,
                text=True,
                timeout=5,
            )
            self.assertEqual(disabled_helper.returncode, 0, disabled_helper.stderr)
            self.assertEqual(json.loads(disabled_helper.stdout)["observed_mode"], 0)
            wait_until(lambda: mode_seen(0))
            mode_monitor = subprocess.run(
                [
                    sys.executable,
                    str(PACKAGE / "examples/subscribe_state.py"),
                    "--bus-root",
                    bus_root,
                    "--modes",
                    "--count",
                    "2",
                    "--timeout",
                    "3",
                ],
                capture_output=True,
                text=True,
                timeout=5,
            )
            self.assertEqual(mode_monitor.returncode, 0, mode_monitor.stderr)
            mode_rows = [json.loads(line) for line in mode_monitor.stdout.splitlines()]
            self.assertEqual(
                {row["topic"]: row["mode"] for row in mode_rows},
                {f"{bus_root}/arm/info/mode": 0, f"{bus_root}/gripper/info/mode": 0},
            )
            # Disabled drains commands while state publication continues.
            read_state()
            held = latest
            send(joint_pub, joint_message(old))
            time.sleep(0.05)
            read_state()
            self.assertEqual(latest, held)
            # control/events is global, independent of bus_root. Never publish
            # Shutdown from tests: a user's live driver could receive it.
            # Address only this SDK-blocked fake process.
            process.send_signal(signal.SIGTERM)
            stdout, stderr = process.communicate(timeout=5)
            self.assertEqual(process.returncode, 0, stderr)
            self.assertEqual(stdout, "")
            self.assertEqual(
                [line for line in stderr.splitlines() if line.startswith("FAKE_GRIPPER")],
                [
                    "FAKE_GRIPPER_WIDTH 100000",
                    "FAKE_GRIPPER_WIDTH 50000",
                    "FAKE_GRIPPER_WIDTH 0",
                    "FAKE_GRIPPER_DISABLED",
                ],
            )
            self.assertIn("FAKE_COMMAND_RUNTIME_EXIT", stderr)
            self.assertIn("PiPER following session:", stderr)
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()

    @unittest.skipUnless(importlib.util.find_spec("pinocchio"), "FK requires Pinocchio")
    def test_runtime_publishes_to_nero_compatible_subscribers_and_exits_on_sigterm(self):
        # Load Nero's independent ctypes definitions to check inter-driver compatibility.
        source = PACKAGE.parent / "nero/src/rollio_device_nero/ipc/types.py"
        spec = importlib.util.spec_from_file_location("nero_ipc_reference", source)
        reference = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(reference)
        bus_root = f"piper-test-{uuid.uuid4().hex}"
        node = create_node()
        arm_service = open_service(
            node, state_topic(bus_root, "arm", "joint_position"), reference.JointVector15
        )
        gripper_service = open_service(
            node, state_topic(bus_root, "gripper", "parallel_position"), reference.ParallelVector2
        )
        arm = arm_service.subscriber_builder().create()
        gripper = gripper_service.subscriber_builder().create()
        pose_service = open_service(
            node, state_topic(bus_root, "arm", "end_effector_pose"), reference.Pose7
        )
        pose = pose_service.subscriber_builder().create()
        inline = f'''driver="piper"
id="fake_can"
interface="fake_can"
bus_root="{bus_root}"
[[channels]]
channel_type="arm"
publish_states=["joint_position", "end_effector_pose"]
[[channels]]
channel_type="gripper"
publish_states=["parallel_position"]
'''
        process = subprocess.Popen(
            [sys.executable, str(PACKAGE / "tests/_fake_publisher.py"), inline],
            env=dict(os.environ, PYTHONPATH=str(PACKAGE / "src")),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        try:
            found = {}
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline and len(found) < 3:
                for name, subscriber in [("arm", arm), ("gripper", gripper), ("pose", pose)]:
                    sample = subscriber.receive()
                    if sample is not None:
                        payload = sample.payload().contents
                        length = 7 if name == "pose" else payload.len
                        found[name] = (payload.timestamp_us, list(payload.values)[:length])
                if process.poll() is not None:
                    self.fail(process.communicate()[1])
                time.sleep(0.01)
            self.assertEqual(set(found), {"arm", "gripper", "pose"})
            self.assertEqual(len(found["arm"][1]), 6)
            for i, value in enumerate(found["arm"][1], 1):
                self.assertAlmostEqual(value, math.radians(i))
            self.assertAlmostEqual(found["gripper"][1][0], 0.07868)
            from rollio_device_piper.kinematics import PiperModel, pose_error

            expected = PiperModel().end_effector_pose7([math.radians(i) for i in range(1, 7)])
            self.assertLess(pose_error(found["pose"][1], expected)[0], 1e-12)
            self.assertLess(pose_error(found["pose"][1], expected)[1], 1e-7)
            self.assertLess(abs(found["arm"][0] / 1e6 - time.time()), 2)
            # The user-facing subscriber also runs in its own process.
            result = subprocess.run(
                [
                    sys.executable,
                    str(PACKAGE / "examples/subscribe_state.py"),
                    "--bus-root",
                    bus_root,
                    "--channel",
                    "arm",
                    "--count",
                    "2",
                    "--pose",
                    "--live",
                    "--timeout",
                    "3",
                ],
                capture_output=True,
                text=True,
                timeout=5,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            received = [json.loads(line) for line in result.stdout.splitlines()]
            self.assertEqual(len(received), 2)
            self.assertTrue(any(row["topic"].endswith("end_effector_pose") for row in received))
            process.send_signal(signal.SIGTERM)
            stdout, stderr = process.communicate(timeout=5)
            self.assertEqual(process.returncode, 0, stderr)
            self.assertIn("FAKE_DISCONNECTED", stderr)
            self.assertEqual(stdout, "")
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
