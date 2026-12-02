"""Cross-process production IPC/controller integration with an ideal fake arm.

SDK import is blocked; this executable cannot open hardware CAN.
"""

# ruff: noqa: E402 -- block SDK imports before loading production modules

import signal
import sys
import threading
import time
from dataclasses import replace
from types import SimpleNamespace

sys.modules["piper_sdk"] = None

from rollio_device_piper.backend import PositionFeedback
from rollio_device_piper.command_runtime import ArmCommandRuntime
from rollio_device_piper.config import load_runtime_config
from rollio_device_piper.ipc.transport import MotionIpc
from rollio_device_piper.kinematics import PiperModel
from rollio_device_piper.motion import JointLimits
from rollio_device_piper.runtime import StatePump
from test_ik import REFERENCE_Q, piper_report
from test_joint_control import FakeBackend


class IdealBackend(FakeBackend):
    def __init__(self):
        super().__init__()
        self.piper = self
        self.width_um = 40_000

    def send_gripper_width(self, width_m, effort_nm):
        assert effort_nm == 1.0
        self.width_um = round(width_m * 1_000_000)
        print(f"FAKE_GRIPPER_WIDTH {self.width_um}", file=sys.stderr)

    def disable_gripper(self):
        print("FAKE_GRIPPER_DISABLED", file=sys.stderr)

    def GetArmGripperMsgs(self):  # noqa: N802
        return SimpleNamespace(
            time_stamp=time.time(), gripper_state=SimpleNamespace(grippers_angle=self.width_um)
        )

    def read(self):
        return replace(super().read(), status_frame_sequence=round(time.monotonic() * 200))

    def select_js_mode(self):
        self.calls.append(("js_mode",))


if __name__ == "__main__":
    config = load_runtime_config(config_inline=sys.argv[1])
    backend = IdealBackend()
    backend.positions = REFERENCE_Q
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    ipc = MotionIpc(config)
    model = PiperModel()
    pump = StatePump(
        config,
        backend.piper,
        ipc,
        model=model,
        joint_reader=lambda *_: PositionFeedback(time.time(), backend.positions),
    )
    try:
        runtime = ArmCommandRuntime(
            config,
            backend,
            ipc,
            JointLimits.from_report(piper_report(), "can0"),
            stop,
            pump,
            model=model,
            gripper_stroke=config.motion.gripper_max_width_m or 0.07,
        )
        runtime.run()
    finally:
        ipc.close()
    print("FAKE_COMMAND_RUNTIME_EXIT", file=sys.stderr)
