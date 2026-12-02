"""HTTP boundary tests with a fake console; never access or start hardware."""
import http.client
import json
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from device_console import make_server


class HttpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.console = Mock()
        cls.console.snapshot.return_value = {'product': 'rollio-device-console'}
        cls.console.monitor_config.return_value = {'previewWebsocketUrl': 'ws://127.0.0.1:19091'}
        cls.server = make_server(cls.console, 0)
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.thread.join(timeout=2)

    def request(self, method='GET', path='/api/state', headers=None, body=None):
        connection = http.client.HTTPConnection('127.0.0.1', self.server.server_port, timeout=3)
        connection.request(method, path, body, headers or {})
        response = connection.getresponse()
        result = (response.status, dict(response.getheaders()), response.read())
        connection.close()
        return result

    def test_static_assets_and_state_are_served(self):
        for path in ('/', '/app.js', '/style.css', '/api/state'):
            code, headers, data = self.request(path=path)
            self.assertEqual(code, 200)
            self.assertTrue(data)
            self.assertEqual(headers['Cache-Control'], 'no-store')
            self.assertIn("frame-ancestors 'none'", headers['Content-Security-Policy'])
        self.assertIn('token', json.loads(self.request()[2]))

    def test_monitor_config_is_same_host_only_and_uses_fixed_source_selector(self):
        code, _, data = self.request(path='/api/monitor-config?source=standalone')
        self.assertEqual(code, 200)
        self.assertEqual(json.loads(data)['previewWebsocketUrl'], 'ws://127.0.0.1:19091')
        self.console.monitor_config.assert_called_with(True)
        self.assertEqual(self.request(path='/api/monitor-config', headers={'Host':'attacker.invalid'})[0],403)
        self.assertEqual(self.request(path='/assets/../../../config/local/xrobot-piper-dual.toml')[0],404)

    def test_dns_rebinding_host_is_rejected(self):
        self.assertEqual(self.request(headers={'Host': 'attacker.invalid'})[0], 403)

    def test_cross_origin_and_missing_token_cannot_act(self):
        self.assertEqual(self.request('POST', '/api/action', body='{}')[0], 403)
        headers = {'X-Console-Token': self.server.token, 'Origin': 'https://attacker.invalid'}
        self.assertEqual(self.request('POST', '/api/action', headers, '{}')[0], 403)

    def test_valid_local_action_is_submitted(self):
        headers = {'X-Console-Token': self.server.token, 'Origin': f'http://127.0.0.1:{self.server.server_port}'}
        self.assertEqual(self.request('POST', '/api/action', headers, '{"action":"scan"}')[0], 202)
        self.console.submit.assert_called_with('scan', {'action': 'scan'})

    def test_unknown_paths_and_invalid_json_rejected(self):
        self.assertEqual(self.request(path='/../../config/local/xrobot-piper-dual.toml')[0], 404)
        headers = {'X-Console-Token': self.server.token}
        for body in ('not json', '[]', 'null', ''):
            self.assertEqual(self.request('POST', '/api/action', headers, body)[0], 400)


if __name__ == '__main__':
    unittest.main()
