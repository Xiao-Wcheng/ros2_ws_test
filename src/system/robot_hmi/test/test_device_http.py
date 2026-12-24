"""Check the exact driver lifecycle interface without networking or hardware."""
from email.message import Message
from io import BytesIO
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from studio_bridge import HOST, PORT, StudioHandler


class DeviceHTTPTest(unittest.TestCase):
    def setUp(self):
        self.devices = Mock()
        self.devices.view.return_value = {'arm': {'ready': False}}
        self.host = f'{HOST}:{PORT}'
        self.origin = f'http://{self.host}'

    def request(self, body=None, *, path='/api/devices', host=None, origin=None,
                marker='devices', mime='application/json'):
        handler = object.__new__(StudioHandler)
        handler.path = path
        handler.headers = Message()
        handler.headers['Host'] = host or self.host
        handler.server = SimpleNamespace(devices=self.devices)
        handler.reply = Mock()
        if body is None:
            handler.do_GET()
        else:
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            handler.rfile = BytesIO(data)
            handler.headers['Origin'] = self.origin if origin is None else origin
            handler.headers['X-Studio-Request'] = marker
            handler.headers['Content-Length'] = str(len(data))
            handler.headers['Content-Type'] = mime
            handler.do_POST()
        return handler.reply.call_args.args[0]

    def test_read_never_spawns_and_only_explicit_requests_pass(self):
        self.assertEqual(self.request(), 200)
        self.devices.change.assert_not_called()
        for device in ('plc', 'scan', 'arm', 'camera'):
            for action in ('connect', 'disconnect'):
                self.assertEqual(self.request(dict(device=device, action=action)), 200)
                self.devices.change.assert_called_with(device, action)

    def test_no_command_routes_foreign_origins_or_extra_arguments(self):
        self.assertEqual(self.request(host='other'), 403)
        ok = dict(device='arm', action='connect')
        for params in (dict(host='other'), dict(origin=''), dict(origin='null'),
                       dict(origin='http://localhost:9000'), dict(marker='')):
            self.assertEqual(self.request(ok, **params), 403)
        for path in ('/api/move', '/api/devices?command=home', '/api/binding', '/api/state'):
            self.assertEqual(self.request(ok, path=path), 404)
        for bad in (dict(ok, allow_motion=True), dict(ok, ip='example'), dict(ok, action='move'),
                    dict(ok, device='shell'), dict(ok, device=[]), b'!', b'a'*257, []):
            self.assertEqual(self.request(bad), 400)
        self.assertEqual(self.request(ok, mime='text/plain'), 400)
        self.devices.change.assert_not_called()

    @patch('studio_bridge.sim_ik.plan')
    def test_offline_ik_is_local_math_only(self, solve):
        args = dict(q_rad=[0]*6, target_mm=[-451, 0, -201], lift_mm=100)
        route = dict(path='/api/simulation/ik', marker='simulation')
        solve.return_value = {'ok': False, 'error': '超出执行范围'}
        self.assertEqual(self.request(args, **route), 200)
        solve.assert_called_once_with(args)
        self.assertEqual(self.request(args, **route, origin='null'), 403)
        self.assertEqual(self.request(args, path=route['path']), 403)
        self.assertEqual(self.request(b'[]'*600, **route), 400)
        self.assertEqual(self.request(args, **route, mime='text/plain'), 400)
        self.assertEqual(solve.call_count, 1)
        self.devices.change.assert_not_called()

    def test_report_conflict_without_retry(self):
        self.devices.change.side_effect = ValueError('already connected')
        self.assertEqual(self.request(dict(device='camera', action='connect')), 409)
        self.devices.change.assert_called_once()
