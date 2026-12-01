import contextlib
import io
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from rollio_device_piper import probe


class ProbeTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        patched = patch.object(probe, "SYS_CLASS_NET", self.root)
        patched.start()
        self.addCleanup(patched.stop)
        self.add_interface("renamed_arm", 280, "0x1")
        self.piper = Mock(
            spec=["ConnectPort", "DisconnectPort", "GetArmJointMsgs", "GetArmGripperMsgs"]
        )
        self.piper.GetArmJointMsgs.side_effect = lambda: SimpleNamespace(
            time_stamp=time.time(),
            joint_state=SimpleNamespace(**{f"joint_{i}": 0 for i in range(1, 7)}),
        )
        self.piper.GetArmGripperMsgs.side_effect = lambda: SimpleNamespace(
            time_stamp=time.time(), gripper_state=SimpleNamespace(grippers_angle=0)
        )
        self.factory = Mock(return_value=self.piper)
        patched = patch.dict(
            sys.modules, {"piper_sdk": SimpleNamespace(C_PiperInterface_V3=self.factory)}
        )
        patched.start()
        self.addCleanup(patched.stop)

    def add_interface(self, name, kind, flags):
        path = self.root / name
        path.mkdir()
        (path / "type").write_text(str(kind))
        (path / "flags").write_text(flags)

    def test_detects_renamed_can_but_not_can_named_ethernet(self):
        self.add_interface("can_fake", 1, "0x1")
        self.assertEqual(probe.list_can_interfaces(), ["renamed_arm"])

    def test_no_interfaces(self):
        with patch.object(probe, "SYS_CLASS_NET", self.root / "absent"):
            self.assertEqual(probe.probe_devices(), [])

    def test_validation_checks_all_requested_channels_and_disconnects(self):
        result = probe.validate_device("renamed_arm")
        self.assertTrue(result.valid)
        self.assertEqual(result.observed_channels, ("arm", "gripper"))
        self.piper.ConnectPort.assert_called_once_with(piper_init=False)
        self.piper.DisconnectPort.assert_called_once_with()

    def test_down_missing_and_unknown_channel_do_not_open_sdk(self):
        self.add_interface("can_down", 280, "0x0")
        self.assertIn("DOWN", probe.validate_device("can_down").reason)
        self.assertFalse(probe.validate_device("missing").valid)
        self.assertFalse(probe.validate_device("renamed_arm", ("camera",)).valid)
        self.factory.assert_not_called()

    def test_missing_gripper_fails_only_when_requested(self):
        self.piper.GetArmGripperMsgs.return_value = SimpleNamespace(time_stamp=0)
        self.piper.GetArmGripperMsgs.side_effect = None
        result = probe.validate_device("renamed_arm", timeout_ms=10)
        self.assertFalse(result.valid)
        self.assertEqual(result.observed_channels, ("arm",))
        self.assertTrue(probe.validate_device("renamed_arm", ("arm",)).valid)

    def test_connect_failure_still_disconnects(self):
        self.piper.ConnectPort.side_effect = RuntimeError("connection failed")
        result = probe.validate_device("renamed_arm")
        self.assertFalse(result.valid)
        self.assertIn("connection failed", result.reason)
        self.piper.DisconnectPort.assert_called_once_with()

    def test_diagnostics_do_not_pollute_stdout(self):
        self.piper.ConnectPort.side_effect = lambda **_: print("SDK diagnostic")
        stdout, stderr = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
            self.assertTrue(probe.validate_device("renamed_arm").valid)
        self.assertEqual(stdout.getvalue(), "")
        self.assertIn("SDK diagnostic", stderr.getvalue())

    def test_probe_requires_fresh_arm_feedback(self):
        entries = probe.probe_devices()
        self.assertEqual(
            entries, [{"id": "renamed_arm", "interface": "renamed_arm", "transport": "can"}]
        )
        self.piper.GetArmJointMsgs.side_effect = None
        self.piper.GetArmJointMsgs.return_value = SimpleNamespace(time_stamp=0)
        self.assertEqual(probe.probe_devices(timeout_ms=10), [])

    def test_probe_shares_budget_between_interfaces(self):
        self.add_interface("another_arm", 280, "0x1")
        result = probe.ValidationResult(True, ("arm",), "ok")
        with patch.object(probe, "validate_device", return_value=result) as validate:
            self.assertEqual(len(probe.probe_devices(100)), 2)
        self.assertLessEqual(validate.call_args_list[0].args[2], 50)

    def test_timeout_must_be_positive(self):
        with self.assertRaises(ValueError):
            probe.probe_devices(0)
        with self.assertRaises(ValueError):
            probe.validate_device("renamed_arm", timeout_ms=-1)
