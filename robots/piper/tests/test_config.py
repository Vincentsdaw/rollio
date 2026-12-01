import copy
import unittest
from pathlib import Path

from rollio_device_piper.config import ConfigError, load_runtime_config, parse_runtime_config

EXAMPLE = Path(__file__).resolve().parents[1] / "examples/read-only-device.toml"


def device_config():
    return {
        "driver": "piper",
        "id": "can0",
        "interface": "can0",
        "bus_root": "piper",
        "channels": [
            {"channel_type": "arm", "dof": 6, "publish_states": ["joint_position"]},
            {"channel_type": "gripper", "dof": 1, "publish_states": ["parallel_position"]},
        ],
    }


class ConfigTests(unittest.TestCase):
    def test_tcp_is_per_device_normalized_and_valid_without_motion(self):
        left = device_config()
        right = device_config()
        left["kinematics"] = {"tcp_pose": [0.01, 0.02, 0.15, 0, 0, 0, 2]}
        self.assertEqual(
            parse_runtime_config(left).kinematics.tcp_pose, (0.01, 0.02, 0.15, 0.0, 0.0, 0.0, 1.0)
        )
        self.assertEqual(parse_runtime_config(right).kinematics.tcp_pose[2], 0.133)
        for value in (
            [],
            "bad",
            {"typo": 1},
            {"tcp_pose": [0] * 7},
            {"tcp_pose": [0, 0, float("nan"), 0, 0, 0, 1]},
            {"tcp_pose": [True, 0, 0, 0, 0, 0, 1]},
        ):
            left["kinematics"] = value
            with self.subTest(value=value), self.assertRaises(ConfigError):
                parse_runtime_config(left)

    def test_fk_example_and_pose_only_arm_configuration(self):
        config = load_runtime_config(config=EXAMPLE.with_name("fk-read-only-device.toml"))
        self.assertEqual(config.arm.publish_states, ("joint_position", "end_effector_pose"))
        data = device_config()
        data["channels"][0]["publish_states"] = ["end_effector_pose"]
        self.assertEqual(parse_runtime_config(data).arm.publish_states, ("end_effector_pose",))
        data["channels"][1]["publish_states"] = ["end_effector_pose"]
        with self.assertRaises(ConfigError):
            parse_runtime_config(data)

    def test_example_from_file_and_inline(self):
        from_file = load_runtime_config(config=EXAMPLE)
        from_inline = load_runtime_config(config_inline=EXAMPLE.read_text(encoding="utf-8"))
        self.assertEqual(from_file, from_inline)
        self.assertEqual(from_file.arm.dof, 6)
        self.assertEqual(from_file.gripper.dof, 1)

    def test_requires_exactly_one_source(self):
        for kwargs in [{}, {"config": EXAMPLE, "config_inline": ""}]:
            with self.subTest(kwargs=kwargs), self.assertRaises(ConfigError):
                load_runtime_config(**kwargs)

    def test_invalid_toml(self):
        with self.assertRaisesRegex(ConfigError, "invalid TOML"):
            load_runtime_config(config_inline="driver = [")

    def test_rejects_project_config(self):
        with self.assertRaisesRegex(ConfigError, "project config"):
            parse_runtime_config({"devices": [device_config()]})

    def test_rejects_wrong_driver_and_missing_fields(self):
        for key, value in [("driver", "agx-nero"), ("id", ""), ("interface", 7), ("bus_root", " ")]:
            data = device_config()
            data[key] = value
            with self.subTest(key=key), self.assertRaises(ConfigError):
                parse_runtime_config(data)

    def test_disabled_channel_is_omitted(self):
        data = device_config()
        data["channels"][1]["enabled"] = False
        parsed = parse_runtime_config(data)
        self.assertIsNotNone(parsed.arm)
        self.assertIsNone(parsed.gripper)

    def test_rejects_empty_or_invalid_channels(self):
        for channels in [[], "arm", [None], [{"channel_type": "camera"}]]:
            data = device_config()
            data["channels"] = channels
            with self.subTest(channels=channels), self.assertRaises(ConfigError):
                parse_runtime_config(data)

    def test_rejects_all_disabled_and_duplicate_channels(self):
        data = device_config()
        for channel in data["channels"]:
            channel["enabled"] = False
        with self.assertRaisesRegex(ConfigError, "no enabled"):
            parse_runtime_config(data)
        data = device_config()
        data["channels"].append(copy.deepcopy(data["channels"][0]))
        with self.assertRaisesRegex(ConfigError, "duplicate channel_type"):
            parse_runtime_config(data)

    def test_rejects_incompatible_channel_parameters(self):
        cases = [
            (0, "dof", 7),
            (1, "dof", 2),
            (1, "dof", True),
            (0, "kind", "camera"),
            (0, "enabled", "false"),
            (0, "mode", "command-following"),
            (0, "publish_states", ["joint_velocity"]),
            (0, "publish_states", []),
            (0, "publish_states", "joint_position"),
            (1, "publish_states", ["parallel_position", "parallel_position"]),
            (1, "publish_states", [{}]),
        ]
        for index, key, value in cases:
            data = device_config()
            data["channels"][index][key] = value
            with self.subTest(index=index, key=key, value=value), self.assertRaises(ConfigError):
                parse_runtime_config(data)

    def test_frequency_defaults_and_overrides(self):
        data = device_config()
        data["channels"][1]["control_frequency_hz"] = 100
        parsed = parse_runtime_config(data)
        self.assertEqual(parsed.arm.control_frequency_hz, 250.0)
        self.assertEqual(parsed.gripper.control_frequency_hz, 100.0)

    def test_rejects_invalid_frequencies(self):
        for value in [0, -1, True, "250", float("nan"), float("inf")]:
            data = device_config()
            data["channels"][0]["control_frequency_hz"] = value
            with self.subTest(value=value), self.assertRaises(ConfigError):
                parse_runtime_config(data)

    def test_motion_opt_in_and_defaults_preserve_read_only_configs(self):
        data = device_config()
        self.assertIsNone(parse_runtime_config(data).motion)
        data["motion"] = {"enabled": True, "limits_report": "/tmp/reviewed-piper-limits.json"}
        parsed = parse_runtime_config(data)
        self.assertEqual(parsed.motion.controller, "js")
        self.assertFalse(parsed.motion.allow_enable)
        self.assertEqual(parsed.arm.mode, "disabled")
        self.assertEqual(parsed.arm.control_frequency_hz, 200)
        self.assertEqual(parsed.gripper.control_frequency_hz, 250)
        data["channels"][0]["mode"] = "command-following"
        data["motion"]["controller"] = "move_j"
        self.assertEqual(parse_runtime_config(data).motion.controller, "move_j")

    def test_gripper_writes_require_explicit_torque_and_an_enabled_channel(self):
        data = device_config()
        motion = data["motion"] = {"enabled": True, "limits_report": "/tmp/report"}
        for effort in (False, "1.0", None, float("nan"), 0, 5.001):
            motion["gripper_effort_nm"] = effort
            with self.subTest(effort=effort), self.assertRaises(ConfigError):
                parse_runtime_config(data)
        motion["gripper_effort_nm"] = 1.0
        self.assertEqual(parse_runtime_config(data).gripper.control_frequency_hz, 200)
        data["channels"][1]["enabled"] = False
        with self.assertRaisesRegex(ConfigError, "enabled gripper"):
            parse_runtime_config(data)

    def test_home_lifecycle_options_are_explicit_booleans(self):
        data = device_config()
        motion = data["motion"] = {"enabled": True, "limits_report": "/tmp/report"}
        self.assertFalse(parse_runtime_config(data).motion.home_on_start)
        self.assertFalse(parse_runtime_config(data).motion.home_on_exit)
        for key in ("home_on_start", "home_on_exit"):
            for invalid in (1, "true", None):
                motion[key] = invalid
                with self.subTest(key=key, invalid=invalid), self.assertRaises(ConfigError):
                    parse_runtime_config(data)
            motion[key] = True
            self.assertTrue(getattr(parse_runtime_config(data).motion, key))

    def test_measured_gripper_width_override_is_explicit_and_validated(self):
        data = device_config()
        motion = data["motion"] = {
            "enabled": True,
            "limits_report": "/tmp/report",
            "gripper_effort_nm": 1.0,
            "gripper_max_width_m": 0.1,
        }
        self.assertEqual(parse_runtime_config(data).motion.gripper_max_width_m, 0.1)
        for invalid in (None, False, "0.1", 0, -0.1, 0.101, float("nan")):
            motion["gripper_max_width_m"] = invalid
            with self.subTest(invalid=invalid), self.assertRaises(ConfigError):
                parse_runtime_config(data)
        motion["gripper_max_width_m"] = 0.1
        del motion["gripper_effort_nm"]
        with self.assertRaisesRegex(ConfigError, "requires gripper_effort_nm"):
            parse_runtime_config(data)

    def test_bad_motion_options_and_unsupported_modes_fail_before_hardware(self):
        cases = [
            False,
            {"enabled": "true"},
            {"enabled": True},
            {"enabled": True, "limits_report": "relative.json"},
            {"enabled": True, "limits_report": "/tmp/report", "controller": "mit"},
            {"enabled": True, "limits_report": "/tmp/report", "allow_enable": "true"},
            {"enabled": False, "unknown_option": 1},
        ]
        for motion in cases:
            data = device_config()
            data["motion"] = motion
            with self.subTest(motion=motion), self.assertRaises(ConfigError):
                parse_runtime_config(data)
        for index, key, value in [
            (0, "mode", "free-drive"),
            (1, "mode", "command-following"),
            (0, "control_frequency_hz", 500),
            (0, "enabled", False),
        ]:
            data = device_config()
            data["motion"] = {"enabled": True, "limits_report": "/tmp/report"}
            data["channels"][index][key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ConfigError):
                parse_runtime_config(data)


if __name__ == "__main__":
    unittest.main()
