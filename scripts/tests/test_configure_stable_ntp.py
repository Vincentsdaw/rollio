import importlib.util
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

SCRIPT = Path(__file__).resolve().parents[1] / 'configure_stable_ntp.py'
SPEC = importlib.util.spec_from_file_location('configure_stable_ntp', SCRIPT)
ntp = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ntp)


class ConfigureStableNtpTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.target = self.root / 'timesyncd.conf.d' / '80-rollio-stable-ntp.conf'
        self.run = Mock()
        self.scan = Mock(return_value=[])
        root = patch.object(ntp.os, 'geteuid', return_value=0)
        root.start()
        self.addCleanup(root.stop)

    def apply(self):
        return ntp.apply_configuration(self.target, scan=self.scan, run=self.run)

    def test_running_collection_blocks_before_writing_or_restarting(self):
        self.scan.return_value = [{'pid': 123, 'command': 'rollio collect'}]
        with self.assertRaisesRegex(RuntimeError, 'still running'):
            self.apply()
        self.assertFalse(self.target.exists())
        self.run.assert_not_called()

    def test_collection_starting_during_install_rolls_back_without_restart(self):
        self.scan.side_effect = [[], [{'pid': 123, 'command': 'rollio-device-piper run'}]]
        with self.assertRaisesRegex(RuntimeError, 'previous configuration restored'):
            self.apply()
        self.assertFalse(self.target.exists())
        self.run.assert_not_called()

    def test_failed_restart_restores_exact_existing_config_and_keeps_backup(self):
        self.target.parent.mkdir()
        original = b'[Time]\nNTP=192.0.2.1\n'
        self.target.write_bytes(original)
        self.target.chmod(0o640)
        self.run.side_effect = [subprocess.CalledProcessError(1, 'systemctl'), None]
        with self.assertRaisesRegex(RuntimeError, 'previous configuration restored'):
            self.apply()
        self.assertEqual(self.target.read_bytes(), original)
        self.assertEqual(self.target.stat().st_mode & 0o777, 0o640)
        backups = list(self.target.parent.glob('*.backup-*'))
        self.assertEqual(len(backups), 1)
        self.assertEqual(backups[0].read_bytes(), original)
        self.assertEqual(self.run.call_count, 2)

    def test_new_drop_in_is_removed_on_restart_failure(self):
        self.run.side_effect = [subprocess.CalledProcessError(1, 'systemctl'), None]
        with self.assertRaises(RuntimeError):
            self.apply()
        self.assertFalse(self.target.exists())

    def test_application_is_idempotent_and_does_not_modify_main_configuration(self):
        original = self.root / 'timesyncd.conf'
        original.write_text('[Time]\n# original\n')
        result = self.apply()
        self.assertTrue(result['changed'])
        self.assertEqual(self.target.read_text(), ntp.CONFIG)
        self.assertEqual(original.read_text(), '[Time]\n# original\n')
        self.run.reset_mock()
        self.assertFalse(self.apply()['changed'])
        self.run.assert_not_called()

    def test_unprivileged_apply_leaves_files_untouched(self):
        with patch.object(ntp.os, 'geteuid', return_value=1000):
            with self.assertRaisesRegex(RuntimeError, 'Root is required'):
                self.apply()
        self.assertFalse(self.target.exists())
        self.run.assert_not_called()

    def test_symlink_destination_is_rejected(self):
        self.target.parent.mkdir()
        real = self.root / 'other'
        real.write_text('keep')
        self.target.symlink_to(real)
        with self.assertRaisesRegex(RuntimeError, 'symlink'):
            self.apply()
        self.assertEqual(real.read_text(), 'keep')
        self.run.assert_not_called()

    def test_process_detection_covers_executable_and_python_entrypoints(self):
        proc = self.root / 'proc'
        proc.mkdir()
        cases = [
            ['/opt/rollio', 'collect', '--config', 'robot.toml'],
            ['/venv/bin/python', '/venv/bin/rollio-device-piper', 'run'],
            ['python', '-m', 'rollio_device_piper.cli', 'run'],
            ['python', 'scripts/configure_stable_ntp.py', '--apply'],
            ['bash', '-c', 'echo rollio collect'],
        ]
        for i, argv in enumerate(cases, 1):
            entry = proc / str(i)
            entry.mkdir()
            (entry / 'cmdline').write_bytes(b'\0'.join(arg.encode() for arg in argv) + b'\0')
        self.assertEqual([p['pid'] for p in sorted(ntp.robot_processes(proc), key=lambda p: p['pid'])], [1, 2, 3])


if __name__ == '__main__':
    unittest.main()
