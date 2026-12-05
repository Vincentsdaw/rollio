import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from rollio_device_piper.config import parse_runtime_config

try:
    import tomllib
except ModuleNotFoundError:
    import tomli as tomllib

PACKAGE = Path(__file__).resolve().parents[1]
PROJECT = PACKAGE.parents[1] / "config/piper-read-only.toml"


class ProjectContractTests(unittest.TestCase):
    def setUp(self):
        self.project = tomllib.loads(PROJECT.read_text())
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.net = Path(directory.name)
        path = self.net / "fake_can"
        path.mkdir()
        (path / "type").write_text("280")
        (path / "flags").write_text("0x1")

    def run_driver(self, *args):
        return subprocess.run(
            [sys.executable, str(PACKAGE / "tests/_fake_driver.py"), str(self.net), *args],
            env=dict(os.environ, PYTHONPATH=str(PACKAGE / "src")),
            capture_output=True,
            text=True,
            timeout=1,
        )

    def test_project_device_slice_loads_with_expected_channels(self):
        device = self.project["devices"][0]
        config = parse_runtime_config(device)
        self.assertEqual(device["executable"], "rollio-device-piper")
        self.assertEqual((config.arm.dof, config.gripper.dof), (6, 1))
        self.assertEqual(config.bus_root, "piper")
        self.assertEqual(device["channels"][0]["recorded_states"], ["joint_position"])

    def test_xrobot_piper_project_matches_trigger_and_tcp_endpoints(self):
        project = tomllib.loads(PROJECT.with_name("xrobot-piper.toml").read_text())
        device_block = project["devices"][1]
        device_block["motion"]["limits_report"] = str(
            (PROJECT.parents[1] / device_block["motion"]["limits_report"]).resolve()
        )
        device = parse_runtime_config(device_block)
        arm, gripper = project["pairings"]
        self.assertEqual((device.arm.mode, device.gripper.mode), ("disabled", "disabled"))
        group = project["control_groups"][0]
        self.assertTrue(group["toggle_disabled_following"])
        self.assertEqual(
            [m["channel_type"] for m in group["members"] if m.get("park_on_operator_disable")],
            ["arm"],
        )
        self.assertEqual(device.motion.controller, "js")
        self.assertTrue(device.motion.home_on_start)
        self.assertTrue(device.motion.home_on_exit)
        self.assertTrue(device.motion.allow_enable)
        self.assertTrue(device.motion.record_home_training_actions)
        self.assertEqual(
            (device.arm.control_frequency_hz, device.gripper.control_frequency_hz), (200, 200)
        )
        self.assertEqual(device.motion.gripper_effort_nm, 1.0)
        self.assertEqual((arm["leader_input"], arm["follower_command"]), ("grip", "end_pose"))
        self.assertEqual(
            (gripper["leader_input"], gripper["follower_command"]), ("trigger", "parallel_position")
        )
        self.assertEqual(gripper["trigger_max_width_m"], device.motion.gripper_max_width_m)
        self.assertEqual(device.motion.gripper_max_width_m, 0.1)
        # Reviewed device report must agree with the installation.
        report = json.loads((PACKAGE / "device-info.json").read_text())
        self.assertEqual(report["gripper"]["max_stroke_m"], device.motion.gripper_max_width_m)

    def test_probe_query_validate_protocol(self):
        # Same command shapes as controller discovery and validation.
        result = self.run_driver("probe", "--json")
        self.assertEqual(result.returncode, 0, result.stderr)
        device_id = json.loads(result.stdout)[0]["id"]
        result = self.run_driver("query", "--json", device_id)
        self.assertEqual(result.returncode, 0, result.stderr)
        response = json.loads(result.stdout)
        self.assertEqual(response["driver"], "piper")
        for channel in response["devices"][0]["channels"]:
            entry = channel["value_limits"][0]
            self.assertEqual(len(entry["min"]), channel["dof"])
            self.assertEqual(len(entry["max"]), channel["dof"])
            self.assertTrue(all(math.isfinite(v) for v in entry["min"] + entry["max"]))
            self.assertTrue(all(lo < hi for lo, hi in zip(entry["min"], entry["max"], strict=True)))
            self.assertEqual(
                channel["supported_commands"],
                ["joint_position", "end_pose"]
                if channel["channel_type"] == "arm"
                else ["parallel_position"],
            )
        result = self.run_driver(
            "validate", device_id, "--channel-type", "arm", "--channel-type", "gripper", "--json"
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(json.loads(result.stdout)["valid"])

    def test_failed_validation_is_valid_json_and_nonzero(self):
        result = self.run_driver("validate", "missing", "--json")
        self.assertEqual(result.returncode, 1)
        self.assertFalse(json.loads(result.stdout)["valid"])

    def test_controller_inline_query_and_runtime_dry_run(self):
        # A device slice serialized as TOML, as build_device_spec does in Rust.
        device = self.project["devices"][0]
        lines = [
            f"{key} = {json.dumps(value)}" for key, value in device.items() if key != "channels"
        ]
        for channel in device["channels"]:
            lines.append("[[channels]]")
            lines.extend(f"{key} = {json.dumps(value)}" for key, value in channel.items())
        inline = "\n".join(lines)
        result = self.run_driver("query", "--json", "--config-inline", inline, device["id"])
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout)["devices"][0]["id"], "can0")
        result = self.run_driver("run", "--config-inline", inline, "--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Enabled channels: arm, gripper", result.stdout)

    def test_invalid_timeout_and_channel_are_rejected(self):
        result = self.run_driver("probe", "--timeout-ms", "0", "--json")
        self.assertEqual(result.returncode, 2)
        result = self.run_driver("validate", "fake_can", "--channel-type", "camera", "--json")
        self.assertEqual(result.returncode, 1)
        self.assertFalse(json.loads(result.stdout)["valid"])
