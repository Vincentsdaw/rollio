"""Offline tests: no robot commands, SDK connections, or service launches."""
import copy
import json
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from device_console import Console, ROLES, ROOT, revision, update_bindings, run
from device_console_can import activate

from configure_piper_host import render
TEMPLATE = render((ROOT / 'config/xrobot-piper-dual.toml').read_text(), ROOT, 'debug')


class ConsoleTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / 'config.toml'
        # All report writes stay in the temporary directory.
        self.template = TEMPLATE.replace(str(ROOT / 'robots/piper/device-info-left.json'), str(Path(self.directory.name) / 'left.json')).replace(str(ROOT / 'robots/piper/device-info-right.json'), str(Path(self.directory.name) / 'right.json'))
        self.path.write_text(self.template)
        self.runner = Mock()
        self.console = Console(self.path, runner=self.runner)
        self.devices = self.console.devices()
        self.bindings = {role: self.devices[role]['id'] for role in ROLES}
        self.rows = [{'id': name, 'index': i, 'up': True, 'state': 'ERROR-ACTIVE', 'bitrate': 1000000, 'port': f'/usb/{i}'} for i, name in enumerate(('can0', 'can1'))]
        self.console.can_scan = Mock(return_value=self.rows)
        self.console.rs_scan = Mock(return_value=[{'id': self.bindings[role]} for role in ROLES[2:4]])
        self.console.video_scan = Mock(return_value=[{'id': self.bindings['third_person']}])
        self.console.adb_scan = Mock(return_value=[{'id': 'headset', 'state': 'device'}])
        self.console.assert_idle = Mock()
        self.console.assert_cameras_available = Mock()
        self.console.port_open = Mock(return_value=True)
        self.console.scan()

    def test_mapping_changes_only_requested_fields(self):
        values = {**self.bindings, 'piper_left': 'can1', 'piper_right': 'can0'}
        import tomllib
        old = tomllib.loads(self.template)
        new = tomllib.loads(update_bindings(self.template, values))
        expected = copy.deepcopy(old)
        for device in expected['devices']:
            if device['name'] in values:
                device['id'] = values[device['name']]
                if device['name'].startswith('piper_'):
                    device['interface'] = values[device['name']]
        self.assertEqual(new, expected)
        self.assertIn('# Flange -> TCP', update_bindings(self.template, values))

    def test_duplicate_roles_and_injection_are_not_accepted(self):
        for values in ({**self.bindings, 'piper_right': 'can0'}, {**self.bindings, 'wrist_right': self.bindings['wrist_left']}, {**self.bindings, 'piper_left': ''}):
            with self.assertRaises(ValueError):
                update_bindings(self.template, values)
        with self.assertRaises(ValueError):
            self.console.save({'revision': revision(self.template), 'bindings': {**self.bindings, 'piper_left': 'can0; reboot'}})
        self.assertEqual(self.path.read_text(), self.template)

    def test_save_preserves_backup_and_invalidates_reports(self):
        self.console.verified['piper_left'] = {'test': True}
        self.console.save({'revision': revision(self.template), 'bindings': self.bindings})
        backup, = self.path.parent.glob('*.backup-*')
        self.assertEqual(backup.read_text(), self.template)
        self.assertEqual(self.console.verified, {})

    def test_conflicting_external_edit_is_not_overwritten(self):
        self.path.write_text(self.template + '\n# external edit\n')
        with self.assertRaisesRegex(ValueError, '其他程序修改'):
            self.console.save({'revision': revision(self.template), 'bindings': self.bindings})
        self.assertTrue(self.path.read_text().endswith('# external edit\n'))

    def test_restricted_authorization_has_actionable_error_without_retry(self):
        for error in ('pkexec must be setuid root', 'The no new privileges flag is set'):
            result = Mock(returncode=1, stderr=error, stdout='')
            with patch('subprocess.run', return_value=result) as command:
                with self.assertRaisesRegex(ValueError, '启动环境不允许系统提权'):
                    run(['pkexec', 'helper'])
                command.assert_called_once()

    def test_read_only_startup_and_scans_do_not_launch_robot(self):
        self.console.snapshot()
        self.runner.assert_not_called()
        self.assertEqual(self.console.processes, {})

    def test_can_requires_physical_confirmation(self):
        with self.assertRaises(ValueError):
            self.console.activate_can({})
        with self.assertRaises(ValueError):
            self.console.inspect_arms({})
        self.runner.assert_not_called()

    def test_ready_can_does_not_prompt_or_toggle_links(self):
        self.console.activate_can({'confirmed': True})
        self.runner.assert_not_called()

    def test_complete_inspection_writes_reports_without_motion(self):
        self.runner.side_effect = lambda args, **_: json.dumps({'interface': args[2], 'complete': True})
        self.console.inspect_arms({'confirmed': True})
        self.assertEqual(set(self.console.verified), set(ROLES[:2]))
        self.assertEqual(len(self.runner.call_args_list), 2)
        for call in self.runner.call_args_list:
            self.assertEqual(call.args[0][1], 'inspect')
            self.assertIn('--json', call.args[0])
        for name in ('left.json', 'right.json'):
            self.assertTrue(json.loads((self.path.parent / name).read_text())['complete'])

    def test_snapshot_invalidates_report_on_external_config_or_report_edit(self):
        self.runner.side_effect = lambda args, **_: json.dumps({'interface': args[2], 'complete': True})
        self.console.inspect_arms({'confirmed': True})
        self.assertTrue(all(self.console.snapshot()['verified'].values()))
        original = self.path.read_text()
        self.path.write_text(original + '\n# external change\n')
        self.assertFalse(any(self.console.snapshot()['verified'].values()))
        self.path.write_text(original)
        (self.path.parent / 'left.json').write_text('{}')
        self.assertFalse(self.console.snapshot()['verified']['piper_left'])
        self.assertTrue(self.console.snapshot()['verified']['piper_right'])

    def test_partial_inspection_never_overwrites_previous_report(self):
        path = self.path.parent / 'left.json'
        path.write_text('previous valid report')
        self.runner.return_value = json.dumps({'interface': 'can0', 'complete': False})
        with self.assertRaises(ValueError):
            self.console.inspect_arms({'confirmed': True})
        self.assertEqual(path.read_text(), 'previous valid report')
        self.assertFalse(self.console.verified)

    def test_unplug_and_replug_invalidates_report(self):
        self.console.verified['piper_left'] = {'fingerprint': self.console.fingerprint(self.rows[0]), 'time': time.time()}
        changed = copy.deepcopy(self.rows)
        changed[0]['index'] = 80
        self.console.can_scan.return_value = changed
        self.console.scan()
        self.assertFalse(self.console.verified)

    def test_scan_failure_is_visible_and_invalidates_ready_state(self):
        self.console.verified['piper_left'] = {'fingerprint': self.console.fingerprint(self.rows[0]), 'time': time.time()}
        self.console.can_scan.side_effect = ValueError('CAN permission denied')
        self.console.scan()
        self.assertIn('permission denied', self.console.inventory['errors']['can'])
        self.assertEqual(self.console.inventory['can'], [])
        self.assertFalse(self.console.verified)

    def test_unauthorized_vr_rejected_before_launch(self):
        self.console.adb_scan.return_value = [{'id': 'headset', 'state': 'unauthorized'}]
        with self.assertRaises(ValueError):
            self.console.connect_vr({'serial': 'headset'})
        self.runner.assert_not_called()

    def test_vr_targets_exact_serial_and_reuses_listener(self):
        self.console.connect_vr({'serial': 'headset'})
        self.runner.assert_called_once_with(['adb', '-s', 'headset', 'reverse', 'tcp:63901', 'tcp:63901'])
        self.assertEqual(self.console.processes, {})

    def test_collect_rejects_missing_confirmation_and_reports(self):
        with self.assertRaises(ValueError):
            self.console.start_collect({})
        with patch('configure_piper_host.missing_runtime', return_value=[]):
            with self.assertRaisesRegex(ValueError, '重新查询'):
                self.console.start_collect({'confirmed': True})
        self.assertEqual(self.console.processes, {})

    def prepare_ready(self):
        self.runner.side_effect = lambda args, **_: json.dumps({'interface': args[2], 'complete': True})
        self.console.inspect_arms({'confirmed': True})
        self.console.vr_serial = 'headset'
        self.runner.side_effect = None
        self.runner.return_value = 'UsbFfs tcp:63901 tcp:63901'

    def test_preflight_rejects_changed_or_expired_report(self):
        self.prepare_ready()
        with patch('configure_piper_host.missing_runtime', return_value=[]):
            self.console.preflight()
            (self.path.parent / 'left.json').write_text('{}')
            with self.assertRaisesRegex(ValueError, '报告已变化'):
                self.console.preflight()
            self.console.verified['piper_left']['time'] -= 901
            with self.assertRaisesRegex(ValueError, '有效期'):
                self.console.preflight()

    def test_preflight_requires_actual_reverse_mapping(self):
        self.prepare_ready()
        self.runner.return_value = ''
        with patch('configure_piper_host.missing_runtime', return_value=[]):
            with self.assertRaisesRegex(ValueError, '转发未建立'):
                self.console.preflight()

    def test_collect_only_launches_after_all_checks(self):
        self.prepare_ready()
        self.console.launch = Mock()
        with patch('configure_piper_host.missing_runtime', return_value=[]):
            self.console.start_collect({'confirmed': True})
        self.console.launch.assert_called_once()
        self.assertEqual(self.console.launch.call_args.args,
                         ('collect', [ROOT / 'target/debug/rollio', 'collect', '--config', self.path]))
        self.assertEqual(self.console.launch.call_args.kwargs['env']['ROLLIO_DATASET_WRITER_SESSION'],
                         self.console.collection_writer_session)

    def test_collection_tasks_alternate_destinations_without_requerying_arms(self):
        self.prepare_ready()
        original = self.console.snapshot()
        new_output = str(self.path.parent / '桌面整理 #1')
        self.console.save_collection_task({'revision': original['revision'], 'selection': '',
                                           'name': '桌面整理', 'output_path': new_output,
                                           'prompt': '把书本和杯子分别放回原位。'})
        selected = self.console.snapshot()
        self.assertEqual(selected['output'], new_output)
        self.assertEqual(selected['collection']['active'], '桌面整理')
        self.assertEqual(selected['collection']['prompts']['桌面整理'], '把书本和杯子分别放回原位。')
        self.assertEqual(selected['bindings'], original['bindings'])
        self.assertTrue(all(selected['verified'].values()))
        self.assertFalse(Path(new_output).exists())
        reloaded = Console(self.path)
        self.assertEqual(reloaded.snapshot()['collection'], selected['collection'])
        self.console.launch = Mock()
        with patch('configure_piper_host.missing_runtime', return_value=[]):
            self.console.start_collect({'confirmed': True})
        self.assertEqual(self.console.launch.call_args.args[1][-2:],
                         ['--episode-prompt', '把书本和杯子分别放回原位。'])
        self.console.save_collection_task({'revision': selected['revision'], 'selection': '当前采集',
                                           'name': '原任务', 'output_path': original['output']})
        self.assertEqual(self.console.snapshot()['collection']['active'], '原任务')
        self.assertEqual(self.console.snapshot()['output'], original['output'])
        self.assertTrue(all(self.console.snapshot()['verified'].values()))
        self.assertEqual(self.console.snapshot()['collection']['tasks']['桌面整理'], new_output)

    def test_collection_tasks_reject_stale_revision_and_shared_directory(self):
        snapshot = self.console.snapshot()
        attempted_output = str((ROOT / snapshot['output']).resolve())
        request = {'selection': '', 'name': '桌面整理', 'output_path': attempted_output}
        with self.assertRaisesRegex(ValueError, '配置已被其他程序修改'):
            self.console.save_collection_task({**request, 'revision': 'old'})
        with self.assertRaisesRegex(ValueError, '此目录已用于'):
            self.console.save_collection_task({**request, 'revision': snapshot['revision']})
        self.assertEqual(self.path.read_text(), self.template)

    def test_incompatible_task_destination_blocks_collect_before_launch(self):
        self.prepare_ready()
        self.console.launch = Mock()

        def run_check(args, **_):
            if '--check-resume' in args:
                raise ValueError('dataset was recorded with a different project config')
            return 'UsbFfs tcp:63901 tcp:63901'

        self.runner.side_effect = run_check
        with patch('configure_piper_host.missing_runtime', return_value=[]):
            with self.assertRaisesRegex(ValueError, '所选目录中的数据集配置'):
                self.console.start_collect({'confirmed': True})
        self.console.launch.assert_not_called()

    def test_job_mutex_and_unknown_commands(self):
        self.console.job = {'action': 'scan', 'status': 'running'}
        with self.assertRaises(ValueError):
            self.console.submit('save', {})
        with self.assertRaises(ValueError):
            self.console.submit('shell', {'command': 'anything'})

    def test_stop_is_graceful_and_never_escalates_to_kill(self):
        import subprocess
        process = Mock()
        process.poll.return_value = None
        process.wait.side_effect = subprocess.TimeoutExpired('collect', 45)
        self.console.processes['collect'] = process
        with self.assertRaisesRegex(ValueError, '没有强制终止'):
            self.console.stop('collect')
        process.send_signal.assert_called_once()
        process.kill.assert_not_called()

    def test_failed_restart_preserves_readable_previous_process_state(self):
        old = Mock()
        old.poll.return_value = 1
        log = self.path.parent / 'previous.log'
        stream = log.open('w')
        stream.write('previous failure')
        stream.flush()
        self.addCleanup(stream.close)
        self.console.processes['collect'] = old
        self.console.process_files['collect'] = stream
        with patch('device_console.ROOT', self.path.parent), patch('subprocess.Popen', side_effect=FileNotFoundError('missing')):
            with self.assertRaises(FileNotFoundError):
                self.console.launch('collect', ['missing-binary'])
        snapshot = self.console.snapshot()
        self.assertEqual(snapshot['processes']['collect']['tail'], 'previous failure')

    def test_collection_waits_for_preview_shutdown_before_preflight(self):
        preview = Mock()
        preview.poll.return_value = None
        self.console.processes['preview'] = preview
        events = []
        self.console.stop = Mock(side_effect=lambda key: events.append(('stop', key)))
        self.console.preflight = Mock(side_effect=lambda: events.append(('check', None)))
        self.console.launch = Mock(side_effect=lambda *args, **kwargs: events.append(('launch', args[0])))
        self.console.start_collect({'confirmed': True})
        self.assertEqual(events, [('stop', 'preview'), ('check', None), ('launch', 'collect')])

    def test_external_camera_owner_blocks_launch_and_is_not_killed(self):
        proc = Mock()
        proc.parent.name = "1234"
        for binary in ("rollio-camera-preview", "rollio-device-realsense", "rollio-device-v4l2", "realsense-viewer"):
            proc.read_bytes.return_value = f"/tmp/{binary}\0run\0".encode()
            with patch('pathlib.Path.glob', return_value=[proc]):
                with self.assertRaisesRegex(ValueError, 'PID 1234'):
                    Console.assert_cameras_available(self.console)
        self.console.assert_cameras_available.side_effect = ValueError('相机被占用')
        self.console.launch = Mock()
        self.console.preflight = Mock()
        for action in (self.console.start_preview, self.console.open_viewer,
                       lambda: self.console.start_collect({'confirmed': True})):
            with self.assertRaisesRegex(ValueError, '相机被占用'):
                action()
        self.console.launch.assert_not_called()
        self.console.preflight.assert_not_called()

    def test_unrelated_process_does_not_block_cameras(self):
        proc = Mock()
        proc.read_bytes.return_value = b'/usr/bin/python3\0unrelated.py\0'
        with patch('pathlib.Path.glob', return_value=[proc]):
            Console.assert_cameras_available(self.console)

    def test_preview_failure_explains_busy_camera(self):
        log = self.path.parent / 'preview.log'
        log.write_text('device-third_person: Device or resource busy (os error 16)')
        self.assertIn('相机被占用', self.console.process_failure('preview', log))

    def test_preview_shutdown_failure_blocks_collection(self):
        preview = Mock()
        preview.poll.return_value = None
        self.console.processes['preview'] = preview
        self.console.stop = Mock(side_effect=ValueError('preview still running'))
        self.console.launch = Mock()
        with self.assertRaisesRegex(ValueError, 'still running'):
            self.console.start_collect({'confirmed': True})
        self.console.launch.assert_not_called()

    def test_recording_guide_follows_configured_controller(self):
        import tomllib
        config = tomllib.loads(self.template)
        guide = self.console.episode_guide(config)
        self.assertEqual((guide['trigger'], guide['abort'], guide['mode'], guide['hold_ms']), ('左 X', '左 Y', '右 A', 150))
        config['control_groups'][0]['episode_controller']['channel_type'] = 'right_controller'
        self.assertEqual(self.console.episode_guide(config)['trigger'], '右 A')
        config['control_groups'] = []
        self.assertIsNone(self.console.episode_guide(config))

    def test_snapshot_exposes_saved_hand_to_interface_routes(self):
        routes = self.console.snapshot()['control_routes']
        self.assertEqual(routes, [
            {'controller': 'left_controller', 'device': 'piper_left', 'interface': self.bindings['piper_left']},
            {'controller': 'right_controller', 'device': 'piper_right', 'interface': self.bindings['piper_right']},
        ])

    def test_monitor_routes_to_shared_collection_preview_without_camera_commands(self):
        config = self.console.monitor_config(False)
        self.assertEqual(config['previewWebsocketUrl'], 'ws://127.0.0.1:3000/ws/preview')
        self.console.preview_port = 19999
        config = self.console.monitor_config(True)
        self.assertEqual(config['previewWebsocketUrl'], 'ws://127.0.0.1:19999')
        self.runner.assert_not_called()

    def test_live_standalone_preview_blocks_configuration_changes(self):
        preview = Mock()
        preview.poll.return_value = None
        self.console.processes['preview'] = preview
        with self.assertRaisesRegex(ValueError, '停止相机预览'):
            Console.assert_idle(self.console)

    def test_standalone_preview_does_not_launch_when_cameras_are_missing(self):
        self.console.rs_scan.return_value = []
        self.console.launch = Mock()
        with self.assertRaisesRegex(ValueError, '未检测到'):
            self.console.start_preview()
        self.console.launch.assert_not_called()

    def test_privileged_helper_rejects_invalid_or_non_can_interface(self):
        for names in (['can0'], ['can0', 'can0'], ['../../etc', 'can1']):
            with self.assertRaises(ValueError):
                activate(names)
        with patch('pathlib.Path.read_text', return_value='1'), patch('subprocess.run') as command:
            with self.assertRaises(ValueError):
                activate(['eth0', 'can1'])
            command.assert_not_called()


if __name__ == '__main__':
    unittest.main()
