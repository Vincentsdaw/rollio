"""Offline deployment-path regression checks, with no hardware access."""

import importlib.util
import unittest
from pathlib import Path

MODULE_PATH = Path(__file__).resolve().parents[1] / "configure_piper_host.py"
spec = importlib.util.spec_from_file_location("configure_piper_host", MODULE_PATH)
host = importlib.util.module_from_spec(spec)
spec.loader.exec_module(host)


class HostConfigTests(unittest.TestCase):
    def test_both_templates_relocate_without_changing_robot_settings(self):
        root = Path('/tmp/host with spaces/引号"目录/Rollio')
        for stem in ("xrobot-piper", "xrobot-piper-dual"):
            template = (host.ROOT / "config" / f"{stem}.toml").read_text()
            original = host.tomllib.loads(template)
            for profile in ("debug", "release"):
                config = host.tomllib.loads(host.render(template, root, profile))
                for before, after in zip(original["devices"], config["devices"], strict=True):
                    for key in ("executable",):
                        if key in after:
                            self.assertTrue(Path(after[key]).is_relative_to(root))
                            if "/target/" in after[key]:
                                self.assertIn(f"/target/{profile}/", after[key])
                            before = {**before, key: after[key]}
                    if "motion" in before:
                        self.assertTrue(Path(after["motion"]["limits_report"]).is_relative_to(root))
                        before = {
                            **before,
                            "motion": {
                                **before["motion"],
                                "limits_report": after["motion"]["limits_report"],
                            },
                        }
                    self.assertEqual(before, after)
                self.assertEqual(original["pairings"], config["pairings"])
                self.assertEqual(original["storage"], config["storage"])

    def test_host_specific_template_is_rejected(self):
        with self.assertRaises(ValueError):
            host.render('executable = "/home/old/bin/driver"', Path("/tmp/new"), "debug")


if __name__ == "__main__":
    unittest.main()
