"""End-to-end tests of /api/real and the dispatcher, without sockets or ROS."""
from concurrent.futures import Future
from email.message import Message
from io import BytesIO
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import real_control as rc
from studio_bridge import HOST, PORT, StudioHandler


class ControlTest(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.graph = [rc.SITE, ('arm', '/'), rc.BRIDGE]
        node = SimpleNamespace(create_timer=lambda seconds, callback: callback,
                               get_node_names_and_namespaces=lambda: self.graph)
        self.owned = set()
        cache = SimpleNamespace(devices=SimpleNamespace(owned=self.owned.__contains__))
        self.control = rc.RealControl(node, cache, clock=lambda: self.now)
        self.server = SimpleNamespace(real=self.control, manual=Mock(), offline=False)
        self.arm = self.link('arm', 'arm_stop')
        self.plc = self.link('chassis', 'chassis_stop', *rc.ACTIONS)
        adapters = patch.object(rc, 'CHANNELS', {
            'arm': (('arm', '/'), lambda *_: self.arm),
            'plc': (rc.BRIDGE, lambda *_: self.plc)})
        adapters.start()
        self.addCleanup(adapters.stop)

    @staticmethod
    def link(*actions):
        return SimpleNamespace(state=Mock(return_value=dict(
            token='v1', busy=False, reasons=dict.fromkeys(actions, ''), message='')),
            submit=Mock(return_value='ok'))

    def advance(self, seconds=.2):
        self.now += seconds
        self.control.timer()

    def request(self, body=None, *, origin=None, marker='real', host=f'{HOST}:{PORT}',
                before_tick=None, mime='application/json'):
        # On the first wait, give the executor one deterministic turn.
        class Scheduled(Future):
            def result(future, timeout=None):
                if before_tick:
                    before_tick()
                self.control.timer()
                return super().result(timeout=0)

        h = object.__new__(StudioHandler)
        h.path, h.server, h.reply = '/api/real', self.server, Mock()
        h.headers = Message()
        h.headers['Host'] = host
        if body is None:
            h.command = 'GET'
            h.do_GET()
        else:
            raw = body if isinstance(body, bytes) else json.dumps(body).encode()
            h.command, h.rfile = 'POST', BytesIO(raw)
            h.headers['Origin'] = 'http://' + host if origin is None else origin
            h.headers['X-Studio-Request'] = marker
            h.headers['Content-Length'] = str(len(raw))
            h.headers['Content-Type'] = mime
            with patch.object(rc, 'Future', Scheduled):
                h.do_POST()
        code, _, data = h.reply.call_args.args
        return code, json.loads(data)

    def command(self, action='arm', **fields):
        if action == 'arm':
            fields.update(joint=1, delta_deg=1)
        return dict(action=action, target='real', operator_confirmed=True,
                    revision=self.control.state()['revision'], **fields)

    def no_dispatch(self):
        self.arm.submit.assert_not_called()
        self.plc.submit.assert_not_called()
        self.server.manual.submit.assert_not_called()

    def test_only_local_studio_and_no_offline_control(self):
        self.advance()
        cmd = self.command()
        self.assertEqual(self.request()[1]['target'], 'real')
        for kwargs in (dict(host='other'), dict(origin='null'), dict(origin=''),
                       dict(origin='http://localhost:1'), dict(marker='manual'),
                       dict(marker='simulation')):
            self.assertEqual(self.request(cmd, **kwargs)[0], 403)
        self.assertEqual(self.request(host='other')[0], 403)
        self.assertEqual(self.request(cmd, mime='text/plain')[0], 400)
        self.server.offline = True
        self.assertEqual(self.request()[0], 403)
        self.assertEqual(self.request(cmd)[0], 403)
        self.server.offline, self.server.real = False, None
        self.assertEqual(self.request(cmd)[0], 403)
        self.no_dispatch()

    def test_no_simulation_coordinates_or_unconfirmed_motion(self):
        self.advance()
        cmd = self.command()
        for bad in (dict(cmd, target='simulation'), dict(cmd, target='mock'),
                    dict(cmd, operator_confirmed=1), dict(cmd, operator_confirmed=False),
                    dict(cmd, xyz=[0]*3), dict(cmd, pose=[0]*6), dict(cmd, permit=True),
                    self.command('single', point_id='1', target_mm=[0]*3),
                    self.command('trigger', session_id=1), self.command('unknown'),
                    b'{"target":"real","target":"simulation"}', b' '*513):
            self.assertEqual(self.request(bad)[0], 400)
        for action in ('single', 'auto'):
            self.assertEqual(self.request(self.command(action, point_id='1'))[0], 409)
        self.no_dispatch()

    def test_discovery_requires_one_site_and_unclaimed_external_driver(self):
        self.graph.remove(rc.SITE)
        self.advance()
        self.assertFalse(self.control.links)
        self.graph.extend([rc.SITE, rc.SITE])
        self.advance(1.1)
        self.assertFalse(self.control.links)
        self.graph.pop()
        self.graph.append(rc.BRIDGE)
        self.owned.add('arm')
        self.advance(1.1)
        self.assertFalse(self.control.links)
        self.assertEqual(self.request(self.command())[0], 409)
        self.no_dispatch()

    def test_dispatch_consumes_revision_and_rechecks_token_at_execution(self):
        self.advance()
        cmd = self.command()
        code, reply = self.request(cmd)
        self.assertEqual(code, 200)
        self.assertNotEqual(reply['revision'], cmd['revision'])
        self.assertEqual(self.request(cmd)[0], 409)
        cmd = self.command()
        self.arm.state.return_value.update(token='new-session')
        self.assertEqual(self.request(cmd)[0], 409)
        self.arm.submit.assert_called_once_with('arm', {'joint': 1, 'delta_deg': 1})
        self.plc.submit.assert_not_called()

    def test_old_revision_expires_without_changes_in_the_driver(self):
        self.advance()
        command = self.command()
        self.advance(31)
        self.assertEqual(self.request(command)[0], 409)
        self.arm.submit.assert_not_called()
        self.plc.submit.assert_not_called()

    def test_stale_snapshot_and_late_request_cannot_run(self):
        self.advance()
        self.now += .9
        self.assertTrue(all(self.request()[1]['reasons'].values()))
        self.assertEqual(self.request(self.command())[0], 409)

        def delay():
            self.now += .41
        self.assertEqual(self.request(self.command(), before_tick=delay)[0], 409)
        self.advance()
        self.no_dispatch()

    def test_cross_channel_interlocks_allow_review_and_stops(self):
        self.plc.state.return_value.update(busy=True)
        self.advance()
        self.assertEqual(self.request(self.command())[0], 409)
        self.assertEqual(self.request(self.command('confirm'))[0], 200)
        self.plc.submit.assert_called_once_with('confirm', {'operator_confirmed': True})
        self.arm.state.return_value.update(busy=True)
        self.plc.state.return_value.update(busy=False)
        self.advance()
        for cmd in (self.command('chassis', direction='forward', amount=5, speed=20),
                    *(self.command(op) for op in rc.ACTIONS)):
            self.assertEqual(self.request(cmd)[0], 409)
        self.assertEqual(self.request(self.command('arm_stop'))[0], 200)
        self.arm.submit.assert_called_once_with('arm_stop', {})
        self.assertEqual(self.plc.submit.call_count, 1)

    def test_stop_preempts_pending_request_and_rejects_second_motion(self):
        self.advance()

        def concurrent_requests():
            self.assertEqual(self.request(self.command('trigger'))[0], 409)
            stop = dict(self.command('chassis_stop'), revision='stale')
            self.assertEqual(self.request(stop)[0], 200)

        self.assertEqual(self.request(self.command(), before_tick=concurrent_requests)[0], 409)
        self.arm.submit.assert_not_called()
        self.plc.submit.assert_called_once_with('chassis_stop', {})

    def test_adapter_failure_blocks_replay_and_locks_snapshot(self):
        self.advance()
        cmd = self.command()
        self.arm.submit.side_effect = RuntimeError('link down')
        self.assertEqual(self.request(cmd)[0], 409)
        self.assertTrue(all(self.request()[1]['reasons'].values()))
        self.assertEqual(self.request(cmd)[0], 409)
        self.assertEqual(self.arm.submit.call_count, 1)
