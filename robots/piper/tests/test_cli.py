import contextlib
import io
import json
import os
import runpy
import subprocess
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = PACKAGE_ROOT / "examples/read-only-device.toml"


class CliTests(unittest.TestCase):
    def run_cli(self, *args):
        # Python 3.11+ 用 -S 隔离 SDK。3.10 需要从 site-packages 加载 tomli。
        isolation = ["-S"] if sys.version_info >= (3, 11) else []
        return subprocess.run(
            [sys.executable, *isolation, "-m", "rollio_device_piper", *args],
            env=dict(os.environ, PYTHONPATH=str(PACKAGE_ROOT / "src")),
            capture_output=True,
            text=True,
        )

    def test_dry_run_file_without_sdk(self):
        result = self.run_cli("run", "--config", str(EXAMPLE), "--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Enabled channels: arm, gripper", result.stdout)
        self.assertEqual(result.stderr, "")

    def test_motion_config_dry_run_without_sdk_and_without_reading_saved_limits(self):
        result = self.run_cli(
            "run", "--config", str(EXAMPLE.with_name("command-following-device.toml")), "--dry-run"
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Motion IPC enabled: controller=js, frequency_hz=200", result.stdout)
        self.assertIn("allow_enable=False", result.stdout)

    @unittest.skipIf(sys.version_info < (3, 11), "-S isolation requires stdlib tomllib")
    def test_arm_command_helper_previews_mode_without_sdk_or_ipc(self):
        result = subprocess.run(
            [
                sys.executable,
                "-S",
                str(PACKAGE_ROOT / "examples/send_arm_command.py"),
                "--mode",
                "command-following",
            ],
            env=dict(os.environ, PYTHONPATH=str(PACKAGE_ROOT / "src")),
            capture_output=True,
            text=True,
            timeout=5,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            json.loads(result.stdout),
            {
                "published": False,
                "requested_mode": "command-following",
                "mode_value": 3,
            },
        )

    def test_controller_style_inline_config(self):
        result = self.run_cli(
            "run", "--config-inline", EXAMPLE.read_text(encoding="utf-8"), "--dry-run"
        )
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_ipc_helper_large_offset_previews_have_no_commissioning_envelope(self):
        helper = runpy.run_path(str(PACKAGE_ROOT / "examples/send_arm_command.py"))
        main = helper["main"]
        for args, baseline, expected in (
            (["--offset-deg", "20", "0", "0", "0", "0", "0"], (0.0,) * 6, 0.3490658503988659),
            (["--offset-m", "0.02", "0", "0"], (0, 0, 0.2, 0, 0, 0, 1), 0.02),
        ):
            stdout = io.StringIO()
            with (
                self.subTest(args=args),
                patch.dict(
                    main.__globals__,
                    {
                        "create_node": Mock(return_value=object()),
                        "fresh_input": Mock(return_value=baseline),
                        "open_service": Mock(side_effect=AssertionError("no actual IPC in test")),
                    },
                ),
                contextlib.redirect_stdout(stdout),
            ):
                self.assertEqual(main(args), 0)
            result = json.loads(stdout.getvalue())
            self.assertFalse(result["published"])
            self.assertAlmostEqual(result["target"][0], expected)

    @unittest.skipIf(sys.version_info < (3, 11), "SDK isolation uses -S on Python 3.11+")
    def test_run_without_sdk_reports_dependency_error(self):
        result = self.run_cli("run", "--config", str(EXAMPLE))
        self.assertEqual(result.returncode, 1)
        self.assertIn("piper_sdk", result.stderr)
        self.assertNotIn("Traceback", result.stderr)
        self.assertEqual(result.stdout, "")

    def test_config_errors_are_readable(self):
        for args in [
            ["--config-inline", "driver = ["],
            ["--config", str(PACKAGE_ROOT / "does-not-exist.toml")],
            ["--config-inline", 'driver = "agx-nero"'],
        ]:
            with self.subTest(args=args):
                result = self.run_cli("run", *args, "--dry-run")
                self.assertEqual(result.returncode, 1)
                self.assertIn("rollio-device-piper:", result.stderr)
                self.assertNotIn("Traceback", result.stderr)

    def test_source_argument_validation(self):
        for args in [[], ["--config", str(EXAMPLE), "--config-inline", ""]]:
            with self.subTest(args=args):
                result = self.run_cli("run", *args, "--dry-run")
                self.assertEqual(result.returncode, 2)

    def test_query_still_outputs_only_json(self):
        result = self.run_cli("query", "--json", "--config-inline", "ignored", "can_test")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stderr, "")
        payload = json.loads(result.stdout)
        self.assertEqual(payload["devices"][0]["id"], "can_test")
        self.assertEqual([c["dof"] for c in payload["devices"][0]["channels"]], [6, 1])


if __name__ == "__main__":
    unittest.main()
