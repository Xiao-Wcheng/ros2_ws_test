"""Exercise the manual bench and HTTP handlers without sockets, ROS or devices."""
from concurrent.futures import ThreadPoolExecutor
from email.message import Message
from io import BytesIO
import json
from pathlib import Path
import sys
from threading import Barrier
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from manual_bench import Conflict, ManualBench  # noqa: E402
from studio_bridge import HOST, PORT, StudioHandler  # noqa: E402


class ManualBenchTest(TestCase):
    def setUp(self):
        self.now = 0.
        self.bench = ManualBench(clock=lambda: self.now)

    def command(self, action, **fields):
        return dict(target='bench', revision=self.bench.state()['revision'],
                    action=action, **fields)

    def send(self, action, **fields):
        return self.bench.submit(self.command(action, **fields))

    def test_only_bench_and_exact_fields_can_change_state(self):
        initial = self.bench.state()
        self.assertTrue(initial['hardware_locked'])
        self.assertFalse(initial['active'])
        begin = self.command('begin')
        for target in ('hardware', 'trigger_only', 'plc', None):
            with self.assertRaises(PermissionError):
                self.bench.submit(dict(begin, target=target))
        for extra in (dict(allow_motion=True), dict(action='enable'), dict(revision=0)):
            with self.assertRaises(ValueError):
                self.bench.submit(dict(begin, **extra))
        with self.assertRaises(Conflict):
            self.send('arm', joint=1, delta_deg=1)
        self.assertEqual(self.bench.state(), initial)

    def test_stop_preserves_previous_position_and_cancels_delayed_updates(self):
        self.send('begin')
        step = self.send('chassis', direction='left', amount=3, speed=50)
        self.assertIsNone(step['exchange']['complete'])
        self.assertEqual(step['x_index'], 0)
        with self.assertRaises(Conflict):
            self.send('arm', joint=1, delta_deg=1)
        self.now += 2
        done = self.bench.state()
        self.assertEqual(done['exchange']['complete'], 'horizontal')
        self.assertEqual(done['x_index'], -3)
        self.send('arm', joint=2, delta_deg=-1)
        self.now += .5
        for action, fields in [('arm', dict(joint=2, delta_deg=5)),
                               ('chassis', dict(direction='right', amount=2, speed=50))]:
            self.send(action, **fields)
            self.now += .25
            stopped = self.send('stop')
            self.assertTrue(stopped['exchange']['cancelled'])
            self.assertEqual(stopped['phase'], 'idle')
            self.assertEqual(stopped['remaining_ms'], 0)
            self.now += 10
            self.assertEqual(self.bench.state(), stopped)
            self.assertEqual(stopped['joints_deg'][1], -1)
            self.assertEqual(stopped['x_index'], -3)

    def test_trigger_falling_edge_requires_review_and_never_retriggers(self):
        self.send('begin')
        for action in ('trigger', 'confirm'):
            with self.assertRaises(Conflict):
                self.send(action, operator_confirmed=True)
        self.send('initialize', operator_confirmed=True)
        with self.assertRaises(ValueError):
            self.send('trigger', operator_confirmed=False)
        high = self.send('trigger', operator_confirmed=True)
        self.assertTrue(high['trigger'])
        first = high['exchange']['request']
        self.assertEqual((first['target'], first['request_id']), ('mock_trigger_only', 1))
        self.now += 2.99
        self.assertTrue(self.bench.state()['trigger'])
        for action in ('trigger', 'confirm', 'initialize'):
            with self.assertRaises(Conflict):
                self.send(action, operator_confirmed=True)
        self.now = 3.
        low = self.bench.state()
        self.assertFalse(low['trigger'])
        self.assertEqual(low['binding'], 'review')
        self.assertNotEqual(low['revision'], high['revision'])
        self.now += 60
        with self.assertRaises(Conflict):
            self.send('trigger', operator_confirmed=True)
        with self.assertRaises(Conflict):
            self.send('chassis', direction='forward', amount=50, speed=10)
        self.assertEqual(self.bench.state(), low)
        ack = self.send('confirm', operator_confirmed=True)
        self.assertEqual(ack['binding'], 'ready')
        self.assertEqual(ack['exchange']['request']['request_id'], 1)
        second = self.send('trigger', operator_confirmed=True)
        self.assertEqual(second['exchange']['request']['request_id'], 2)

    def test_competing_operators_cannot_share_a_revision(self):
        self.send('begin')
        self.send('initialize', operator_confirmed=True)
        command = self.command('trigger', operator_confirmed=True)
        start = Barrier(2, timeout=5)

        def trigger():
            start.wait()
            try:
                return self.bench.submit(command)['trigger']
            except Conflict:
                return False

        with ThreadPoolExecutor(max_workers=2) as pool:
            jobs = [pool.submit(trigger) for _ in range(2)]
            self.assertCountEqual([job.result() for job in jobs], [True, False])
        self.send('reset')
        ready = self.send('initialize', operator_confirmed=True)
        with self.assertRaises(Conflict):
            self.bench.submit(command)
        self.assertEqual(self.bench.state(), ready)
        self.assertFalse(self.send('end')['active'])

    def request(self, body=None, *, host=f'{HOST}:{PORT}', headers=None, extra=()):
        handler = object.__new__(StudioHandler)
        handler.path = '/api/manual'
        handler.server = SimpleNamespace(manual=self.bench, offline=True)
        handler.reply = Mock()
        handler.headers = Message()
        handler.headers['Host'] = host
        handler.command = 'GET' if body is None else 'POST'
        if body is None:
            handler.do_GET()
        else:
            raw = body if isinstance(body, bytes) else json.dumps(body).encode()
            handler.rfile = BytesIO(raw)
            fields = {'Origin': 'http://' + host, 'Content-Type': 'application/json',
                      'X-Studio-Request': 'manual', 'Content-Length': str(len(raw))}
            fields.update(headers or {})
            for key, value in (*fields.items(), *extra):
                if value is not None:
                    handler.headers[key] = value
            handler.do_POST()
        handler.reply.assert_called_once()
        status, content_type, payload = handler.reply.call_args.args
        self.assertEqual(content_type, 'application/json')
        return status, json.loads(payload)

    def test_http_local_get_post_conflict_and_hardware_lock(self):
        local = f'localhost:{PORT}'
        self.assertEqual(self.request(), (200, self.bench.state()))
        self.assertEqual(self.request(host=local), (200, self.bench.state()))
        begin = self.command('begin')
        self.assertEqual(self.request(dict(begin, target='hardware'))[0], 403)
        status, state = self.request(begin, host=local)
        self.assertEqual(status, 200)
        self.assertTrue(state['active'] and state['hardware_locked'])
        self.assertEqual(self.request(begin)[0], 409)
        self.assertEqual(self.request(self.command('stop'))[0], 409)
        self.assertEqual(self.request(), (200, state))

    def test_http_requires_local_host_matching_origin_and_manual_marker(self):
        begin = self.command('begin')
        for body in (None, begin):
            self.assertEqual(self.request(body, host='other')[0], 403)
        for headers in ({'Origin': None}, {'Origin': f'http://localhost:{PORT}'},
                        {'X-Studio-Request': None}, {'X-Studio-Request': 'devices'}):
            self.assertEqual(self.request(begin, headers=headers)[0], 403)
        self.assertFalse(self.bench.state()['active'])

    def test_http_requires_one_bounded_json_body(self):
        begin = json.dumps(self.command('begin')).encode()
        for headers in ({'Content-Type': 'text/plain'}, {'Transfer-Encoding': 'chunked'},
                        {'Content-Length': None}, {'Content-Length': 'invalid'},
                        {'Content-Length': str(len(begin) + 1)}):
            self.assertEqual(self.request(begin, headers=headers)[0], 400)
        duplicate_length = [('Content-Length', str(len(begin)))]
        self.assertEqual(self.request(begin, extra=duplicate_length)[0], 400)
        for bad in (b'', b'{', b'{"target":"bench",' + begin[1:], begin.ljust(513),
                    self.command('unknown')):
            self.assertEqual(self.request(bad)[0], 400)
        self.assertFalse(self.bench.state()['active'])
        self.assertEqual(self.request(begin.ljust(512))[0], 200)
