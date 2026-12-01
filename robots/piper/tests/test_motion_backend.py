import importlib.util
import math
import struct
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from rollio_device_piper.backend import (
    FrameWatchdog,
    JointMotionBackend,
    joint_positions_to_sdk,
    select_joint_position_mode,
    write_joint_positions_rad,
)


def frame(can_id, data=b"\x00" * 8, **overrides):
    values = dict(
        arbitration_id=can_id,
        data=data,
        is_extended_id=False,
        is_error_frame=False,
        is_remote_frame=False,
        timestamp=time.time(),
    )
    values.update(overrides)
    return SimpleNamespace(**values)


class CommandEncodingTests(unittest.TestCase):
    def test_radians_to_signed_millidegrees(self):
        piper = Mock(spec=["JointCtrl"])
        write_joint_positions_rad(piper, [0, math.pi / 2, -math.pi / 2, math.pi / 180, 0, 0])
        piper.JointCtrl.assert_called_once_with(0, 90000, -90000, 1000, 0, 0)

    def test_rejects_entire_invalid_command_before_send(self):
        piper = Mock(spec=["JointCtrl"])
        for values in (
            [0] * 5,
            [0] * 7,
            [False] * 6,
            ["0"] * 6,
            [float("nan")] * 6,
            [float("inf")] * 6,
            [1e308] * 6,
            [1e7] * 6,
        ):
            with self.subTest(values=values), self.assertRaises(ValueError):
                write_joint_positions_rad(piper, values)
        piper.JointCtrl.assert_not_called()

    def test_position_mode_and_commissioning_speed_ratio(self):
        piper = Mock(spec=["MotionCtrl_2"])
        select_joint_position_mode(piper)
        piper.MotionCtrl_2.assert_called_once_with(
            ctrl_mode=1, move_mode=1, move_spd_rate_ctrl=10, is_mit_mode=0
        )
        for speed in [0, 11, True, 1.5]:
            with self.assertRaises(ValueError):
                select_joint_position_mode(piper, speed)
        self.assertEqual(piper.MotionCtrl_2.call_count, 1)


class FrameWatchdogTests(unittest.TestCase):
    def setUp(self):
        self.now = 1.0
        self.watchdog = FrameWatchdog(clock=lambda: self.now)

    def test_each_joint_pair_and_each_motor_must_keep_updating(self):
        for can_id in self.watchdog.REQUIRED_IDS:
            self.watchdog.record(frame(can_id))
        self.watchdog.check()
        self.now += 0.21
        for can_id in self.watchdog.REQUIRED_IDS:
            if can_id not in (0x2A6, 0x263):
                self.watchdog.record(frame(can_id))
        with self.assertRaisesRegex(RuntimeError, "0x2A6, 0x263"):
            self.watchdog.check()

    def test_queued_old_or_filtered_joint_data_is_rejected(self):
        self.watchdog.record(frame(0x2A5))
        self.watchdog.record(frame(0x2A5, timestamp=time.time() - 1.0))
        self.assertNotIn(0x2A5, self.watchdog.received)
        self.watchdog.record(frame(0x2A5, struct.pack(">ii", 3_000_001, 0)))
        self.assertNotIn(0x2A5, self.watchdog.received)

    def test_invalid_frame_never_counts_as_feedback(self):
        for bad in [
            None,
            frame(0x2A5, b"\x00"),
            frame(0x2A5, is_remote_frame=True),
            frame(0x2A5, is_error_frame=True),
            frame(0x2A5, is_extended_id=True),
        ]:
            self.watchdog.record(bad)
        self.assertEqual(self.watchdog.received, {})
        with self.assertRaises(RuntimeError):
            self.watchdog.check()

    def test_status_counter_only_advances_on_valid_fresh_status_frames(self):
        self.watchdog.record(frame(0x2A5))
        self.watchdog.record(frame(0x2A1, timestamp=time.time() - 1))
        self.watchdog.record(frame(0x2A1, b"\x00"))
        self.assertEqual(self.watchdog.status_frame_sequence, 0)
        self.watchdog.record(frame(0x2A1))
        self.watchdog.record(frame(0x2A1))
        self.assertEqual(self.watchdog.status_frame_sequence, 2)


class MotionBackendTests(unittest.TestCase):
    def setUp(self):
        self.piper = Mock(
            spec=[
                "GetArmJointMsgs",
                "GetArmStatus",
                "GetArmLowSpdInfoMsgs",
                "EnableArm",
                "DisconnectPort",
            ]
        )
        self.piper.GetArmJointMsgs.return_value = SimpleNamespace(
            time_stamp=time.time(),
            joint_state=SimpleNamespace(**{f"joint_{i}": 0 for i in range(1, 7)}),
        )
        self.status = SimpleNamespace(
            arm_status=0, err_code=0, ctrl_mode=1, mode_feed=1, motion_status=0
        )
        self.piper.GetArmStatus.return_value = SimpleNamespace(arm_status=self.status)
        self.motors = SimpleNamespace(
            **{
                f"motor_{i}": SimpleNamespace(
                    can_id=0x260 + i,
                    foc_status_code=0x40,
                    foc_status=SimpleNamespace(driver_enable_status=True),
                )
                for i in range(1, 7)
            }
        )
        self.piper.GetArmLowSpdInfoMsgs.return_value = self.motors
        self.watchdog = FrameWatchdog()
        for can_id in self.watchdog.REQUIRED_IDS:
            self.watchdog.record(frame(can_id))
        self.backend = JointMotionBackend(self.piper, self.watchdog)

    def test_copies_positions_enable_and_mode(self):
        state = self.backend.read()
        self.assertEqual(state.positions, (0.0,) * 6)
        self.assertTrue(all(state.enabled))
        self.assertTrue(state.can_joint_mode)

    def test_runtime_state_read_preserves_source_time_and_requires_all_guard_frames(self):
        state = self.backend.read_joint_state(0.5)
        self.assertEqual(state.values, (0.0,) * 6)
        self.assertEqual(state.timestamp_s, self.piper.GetArmJointMsgs.return_value.time_stamp)
        self.watchdog.received.pop(0x2A6)
        with self.assertRaisesRegex(RuntimeError, "0x2A6"):
            self.backend.read_joint_state()

    def test_status_or_driver_fault_blocks_read(self):
        self.status.err_code = 1
        with self.assertRaisesRegex(RuntimeError, "arm fault"):
            self.backend.read()
        self.status.err_code = 0
        for fault in [1, 2, 4, 8, 16, 32, 128]:
            self.motors.motor_4.foc_status_code = 0x40 | fault
            with self.subTest(fault=fault), self.assertRaisesRegex(RuntimeError, "joint 4"):
                self.backend.read()

    def test_enable_only_six_arm_motors(self):
        self.backend.enable()
        self.assertEqual(
            [c.args for c in self.piper.EnableArm.call_args_list], [(i,) for i in range(1, 7)]
        )


@unittest.skipUnless(importlib.util.find_spec("piper_sdk"), "installed PiPER SDK required")
class InstalledSdkParserTests(unittest.TestCase):
    def test_real_sdk_decodes_guard_fields_without_opening_can(self):
        import piper_sdk
        from can import Message

        # can_auto_init=False: no socket, threads, motor or parameter commands.
        class OfflinePiper(piper_sdk.C_PiperInterface_V3):
            def __init__(self, interface):
                super().__init__(interface, judge_flag=False, can_auto_init=False)

            def ConnectPort(self, *, piper_init):  # noqa: N802
                assert piper_init is False

            def DisconnectPort(self):  # noqa: N802
                pass

        with patch.object(piper_sdk, "C_PiperInterface_V3", OfflinePiper):
            backend = JointMotionBackend.connect("piper-parser-unit-test")
        piper = backend.piper
        packets = {
            0x2A1: bytes([1, 0, 1, 0, 0, 0, 0, 0]),
            0x2A8: struct.pack(">ihBB", 35000, 0, 0x40, 0),
            0x2A5: struct.pack(">ii", 1000, 2000),
            0x2A6: struct.pack(">ii", -3000, 4000),
            0x2A7: struct.pack(">ii", 5000, -6000),
            **{i: bytes([0, 0, 0, 0, 0, 0x40, 0, 0]) for i in range(0x261, 0x267)},
        }
        for can_id, data in packets.items():
            packet = Message(
                arbitration_id=can_id, data=data, is_extended_id=False, timestamp=time.time()
            )
            piper.ParseCANFrame(packet)
        state = backend.read()
        self.assertEqual(
            joint_positions_to_sdk(state.positions), (1000, 2000, -3000, 4000, 5000, -6000)
        )
        self.assertTrue(state.can_joint_mode)
        self.assertTrue(all(state.enabled))
        self.assertEqual(state.ctrl_mode, 1)
        self.assertEqual(state.mode_feed, 1)
        self.assertEqual(state.motion_status, 0)
        self.assertEqual(state.status_frame_sequence, 1)
        self.assertEqual(backend.read().status_frame_sequence, 1)
        # Encode the installed SDK's real 0x159 frames into a mock transport.
        wire = Mock()
        wire.SendCanMessage.return_value = wire.CAN_STATUS.SEND_MESSAGE_SUCCESS
        piper._arm_can = wire
        backend.send_gripper_width(0.035, 1.0)
        backend.send_gripper_width(0.1, 1.0)
        backend.disable_gripper()
        self.assertEqual(
            [(call.args[0], bytes(call.args[1])) for call in wire.SendCanMessage.call_args_list],
            [
                (0x159, struct.pack(">iHBB", 35000, 1000, 1, 0)),
                (0x159, struct.pack(">iHBB", 100000, 1000, 1, 0)),
                (0x159, bytes(8)),
            ],
        )
        for mode, status in ((1, 0x40), (0, 0x44)):
            piper.ParseCANFrame(
                Message(
                    arbitration_id=0x2A8,
                    data=struct.pack(">ihBB", 35000, 0, status, mode),
                    is_extended_id=False,
                    timestamp=time.time(),
                )
            )
            with self.assertRaisesRegex(RuntimeError, "width mode"):
                backend.send_gripper_width(0.035, 1.0)
        self.assertEqual(wire.SendCanMessage.call_count, 3)
