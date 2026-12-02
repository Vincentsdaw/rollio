"""Integration-test process: real runtime and IPC, fake CAN SDK only."""

# ruff: noqa: N802 -- method names must match the vendor SDK

import struct
import sys
import threading
import time
from types import SimpleNamespace


class FakePiper:
    def __init__(self, interface):
        assert interface == "fake_can"
        self.stop = threading.Event()
        self.thread = None

    def ConnectPort(self, *, piper_init):
        assert piper_init is False

        # Feed the production per-frame collector through its SDK callback.
        def emit():
            while not self.stop.is_set():
                for i, can_id in enumerate((0x2A5, 0x2A6, 0x2A7)):
                    self.ParseCANFrame(
                        SimpleNamespace(
                            arbitration_id=can_id,
                            timestamp=time.time(),
                            data=struct.pack(">ii", (2 * i + 1) * 1000, (2 * i + 2) * 1000),
                            is_error_frame=False,
                            is_remote_frame=False,
                            is_extended_id=False,
                        )
                    )
                self.stop.wait(0.005)

        self.thread = threading.Thread(target=emit)
        self.thread.start()

    def ParseCANFrame(self, frame):
        pass

    def DisconnectPort(self):
        self.stop.set()
        if self.thread is not None:
            self.thread.join(timeout=1)
        print("FAKE_DISCONNECTED", file=sys.stderr, flush=True)

    def GetArmJointMsgs(self):
        return SimpleNamespace(
            time_stamp=time.time(),
            joint_state=SimpleNamespace(**{f"joint_{i}": i * 1000 for i in range(1, 7)}),
        )

    def GetArmGripperMsgs(self):
        return SimpleNamespace(
            time_stamp=time.time(), gripper_state=SimpleNamespace(grippers_angle=78680)
        )


if __name__ == "__main__":
    sys.modules["piper_sdk"] = SimpleNamespace(C_PiperInterface_V3=FakePiper)
    # Go through the real CLI, not a separate simulation branch in the driver.
    from rollio_device_piper.cli import main

    raise SystemExit(main(["run", "--config-inline", sys.argv[1]]))
