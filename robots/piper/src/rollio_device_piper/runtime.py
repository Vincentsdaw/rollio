"""State publication; explicit [motion] configurations use the command runtime."""

import signal
import sys
import threading
import time

from .backend import read_gripper_feedback, read_joint_feedback
from .config import RuntimeConfig

MAX_FEEDBACK_AGE_S = 0.5
STARTUP_TIMEOUT_S = 5.0


class StatePump:
    """Poll each configured channel; publish only when its SDK timestamp advances."""

    def __init__(self, config, piper, ipc, *, clock=time.monotonic, model=None, joint_reader=None):
        self.piper = piper
        self.ipc = ipc
        self.clock = clock
        self.started_at = clock()
        self.channels = [c for c in (config.arm, config.gripper) if c is not None]
        self.next_due = {c.channel_type: self.started_at for c in self.channels}
        self.last_source_us = {}
        self.last_received = {}
        self.next_mode = self.started_at
        self.model = model
        self.joint_reader = joint_reader
        if (
            config.arm is not None
            and "end_effector_pose" in config.arm.publish_states
            and self.model is None
        ):
            from .kinematics import PiperModel

            self.model = PiperModel(tcp_pose=config.kinematics.tcp_pose)

    def step(self, *, ignore_shutdown=False) -> bool:
        if not ignore_shutdown and self.ipc.shutdown_requested():
            return False
        now = self.clock()
        if now >= self.next_mode:
            self.ipc.publish_mode()
            self.next_mode = now + 1.0
        for channel in self.channels:
            name = channel.channel_type
            if now < self.next_due[name]:
                continue
            self.next_due[name] = now + 1.0 / channel.control_frequency_hz
            reader = (
                (self.joint_reader or read_joint_feedback)
                if name == "arm"
                else read_gripper_feedback
            )
            feedback = reader(self.piper, MAX_FEEDBACK_AGE_S)
            if feedback is not None:
                source_us = round(feedback.timestamp_s * 1_000_000)
                if source_us > self.last_source_us.get(name, 0):
                    if name != "arm" or "joint_position" in channel.publish_states:
                        self.ipc.publish(name, source_us, list(feedback.values))
                    if name == "arm" and "end_effector_pose" in channel.publish_states:
                        # Same measured angles and original source time as joint_position.
                        self.ipc.publish_pose(
                            source_us, self.model.end_effector_pose7(feedback.values)
                        )
                    self.last_source_us[name] = source_us
                    self.last_received[name] = now
            limit = MAX_FEEDBACK_AGE_S if name in self.last_received else STARTUP_TIMEOUT_S
            last = self.last_received.get(name, self.started_at)
            if now - last > limit:
                raise RuntimeError(
                    f"{name}: no fresh feedback for {limit:g} s; check CAN and power"
                )
        return True

    def wait_s(self) -> float:
        return max(0.0, min(0.05, min(self.next_due.values()) - self.clock()))


def run_device(config: RuntimeConfig) -> int:
    if config.motion is not None:
        from .command_runtime import run_motion_device

        return run_motion_device(config)

    from piper_sdk import C_PiperInterface_V3

    from .ipc.transport import ReadOnlyIpc

    stop = threading.Event()
    old_handlers = {}
    ipc = None
    piper = None
    observed = None
    try:
        for name in ("SIGINT", "SIGTERM", "SIGHUP"):
            signum = getattr(signal, name, None)
            if signum is not None:
                old_handlers[signum] = signal.signal(signum, lambda *_: stop.set())
        with_fk = config.arm is not None and "end_effector_pose" in config.arm.publish_states
        model = None
        if with_fk:
            from .kinematics import PiperModel

            model = PiperModel(tcp_pose=config.kinematics.tcp_pose)
        ipc = ReadOnlyIpc(config)
        joint_reader = None
        if with_fk:
            from .kinematics_feedback import KinematicsBackend

            observed = KinematicsBackend.connect(config.interface)
            piper = observed.piper

            def joint_reader(*_):
                return observed.read_joints()
        else:
            piper = C_PiperInterface_V3(config.interface)
            # Skip SDK initialization queries/settings; receive feedback only.
            piper.ConnectPort(piper_init=False)
        pump = StatePump(config, piper, ipc, model=model, joint_reader=joint_reader)
        print(f"PiPER read-only publisher started on {config.interface}", file=sys.stderr)
        while not stop.is_set() and pump.step():
            stop.wait(pump.wait_s())
        return 0
    finally:
        try:
            if observed is not None:
                observed.close()
            elif piper is not None:
                piper.DisconnectPort()
        finally:
            if ipc is not None:
                ipc.close()
            for signum, handler in old_handlers.items():
                signal.signal(signum, handler)
