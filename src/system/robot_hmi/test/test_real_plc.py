"""Exercise the real PLC client with an in-process graph and fake transport."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace as Object
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import real_plc as p


def endpoint(owner):
    return Object(node_name=owner[0], node_namespace=owner[1], endpoint_gid=owner[0].encode())


class Graph:
    me = ('studio_viewer', '/')

    def __init__(self):
        self.writers = {key: [endpoint(p.BRIDGE)] for key in
                        (p.ACK, p.COMPLETE, p.FAULT, p.BINDING, p.STATUS)}
        self.writers[p.INTERLOCK] = [endpoint(p.SITE)]
        self.sent, self.calls, self.listeners, self.clients = [], [], {}, {}
        self.services = {p.BRIDGE: [(p.BIND, ['robot_interfaces/srv/Bind']),
                                    (p.READY, ['std_srvs/srv/Trigger'])],
                         p.SITE: [(p.STOP, ['std_srvs/srv/Trigger'])], self.me: []}
        self.response = Object(success=True, accepted=True)

    def create_client(self, kind, key):
        def request(data):
            self.calls.append((key, data))
            return Object(done=lambda: True, result=lambda: self.response)
        return Object(service_is_ready=lambda: True, call_async=request)

    def create_subscription(self, kind, key, callback, depth):
        self.listeners[key] = callback

    def create_publisher(self, kind, key, depth):
        self.writers[key] = [endpoint(self.me)]
        return Object(key=key, get_subscription_count=lambda: 1,
                      publish=lambda msg: self.sent.append((key, msg.cmd, msg.value, msg.request_id)))

    def destroy_publisher(self, pub):
        self.writers.pop(pub.key)

    def create_timer(self, interval, callback):
        self.tick = callback

    def get_name(self):
        return self.me[0]

    def get_namespace(self):
        return '/'

    def get_parameter(self, key):
        return Object(value=False)

    def get_node_names_and_namespaces(self):
        return list(self.services)

    def get_service_names_and_types_by_node(self, *node):
        return self.services[node]

    def get_client_names_and_types_by_node(self, *node):
        return self.clients.get(node, [])

    def get_publishers_info_by_topic(self, key):
        return self.writers.get(key, [])

    def get_subscriptions_info_by_topic(self, key):
        return [endpoint(p.BRIDGE)]

    def count_publishers(self, key):
        return len(self.get_publishers_info_by_topic(key))


class RealPLCTest(unittest.TestCase):
    def setUp(self):
        self.ns = 1_000_000_000
        self.graph = Graph()
        self.cache = Object(devices=Object(owned=lambda _: False))
        svc = Object(Request=Object)
        self.client = p.RealPLC(self.graph, self.cache, types=(Object, svc, Object, Object, svc),
                                clock=lambda: self.ns/1e9, wall=lambda: self.ns)
        self.drive = dict(direction='right', amount=2, speed=25)
        self.confirm = dict(operator_confirmed=True)
        self.binding = dict(mode='trigger_only', feedback_valid=True, trigger_only=True, phase=0,
                            trigger=False, session_id=808, request_id=0, needs_initial_check=False,
                            ready=True, busy=False, plc_fault=False, done=False, arm_at_point=False)
        self.site = dict.fromkeys(p.AUX, True)
        self.site.update(arm_at_point=False, session_id='808')
        self.state()
        self.emit(p.STATUS, 'CONNECTED')
        self.interlock()
        self.interlock()

    def emit(self, key, msg, age=0):
        self.ns += 1_000_000
        self.graph.listeners[key](Object(data=msg) if isinstance(msg, str) else msg,
                                  dict(source_timestamp=self.ns-age))

    def interlock(self, **changes):
        self.site.update(changes)
        self.emit(p.INTERLOCK, json.dumps(dict(self.site, sample_ns=str(self.ns))))

    def state(self, **changes):
        self.binding.update(changes)
        self.emit(p.BINDING, Object(**self.binding))

    def fire_position(self):
        self.interlock(arm_home=False, arm_at_point=True, tool_clear=False)

    def no_write(self):
        with self.assertRaises(ValueError):
            self.client.submit('chassis', self.drive)
        with self.assertRaises(ValueError):
            self.client.submit('trigger', self.confirm)
        self.assertEqual((self.graph.calls, self.graph.sent), ([], []))

    def test_no_claim_on_load_and_no_writes_when_expired(self):
        token = self.client.state()['token']
        self.assertFalse(self.graph.count_publishers(p.MOVE))
        self.interlock()
        self.assertEqual(self.client.state()['token'], token)
        self.ns += 300_000_000
        self.no_write()
        self.interlock()
        self.no_write()
        self.interlock(permit=False)
        self.no_write()
        self.interlock(session_id='809')
        self.no_write()
        self.emit(p.INTERLOCK, '{}')
        self.no_write()

    def test_mock_private_conflicting_and_stale_feedback(self):
        self.state(mode='mock_trigger_only')
        self.no_write()
        self.state(mode='trigger_only')
        self.cache.devices.owned = lambda _: True
        self.no_write()
        self.cache.devices.owned = lambda _: False
        self.graph.writers[p.MOVE] = [endpoint(('other', '/'))]
        self.no_write()
        self.graph.writers.pop(p.MOVE)
        self.graph.writers[p.STATUS] *= 2
        self.no_write()
        self.graph.writers[p.STATUS].pop()
        self.emit(p.BINDING, Object(**self.binding), age=1_000_000_000)
        self.no_write()

    def test_chassis_checks_stop_owner_and_setpoint_format(self):
        self.graph.services[p.SITE] = []
        self.no_write()
        self.graph.services[p.BRIDGE].append((p.STOP, ['std_srvs/srv/Trigger']))
        self.no_write()
        with self.assertRaises(ValueError):
            self.client.submit('chassis', dict(self.drive, speed=0))

    def move(self):
        self.client.submit('chassis', self.drive)
        self.assertEqual(self.graph.sent, [])
        self.graph.tick()
        self.emit(p.ACK, 'cmd=13;ok=1')
        self.emit(p.ACK, 'cmd=15;ok=1')
        self.emit(p.ACK, 'cmd=9;ok=1')

    def test_command_sequence_and_distinct_standstill(self):
        self.move()
        self.assertEqual(self.graph.sent, [(p.SET, 13, 2., 0), (p.SET, 15, 25., 0), (p.MOVE, 9, 0., 0)])
        self.interlock(chassis_stopped=False)
        self.emit(p.COMPLETE, 'horizontal')
        self.graph.tick()
        self.assertTrue(self.client.state()['busy'])
        self.ns += 1_000_000
        self.interlock(chassis_stopped=True)
        self.graph.tick()
        self.assertFalse(self.client.state()['busy'])
        self.assertFalse(self.graph.count_publishers(p.MOVE))

    def test_no_continuation_after_wrong_ack(self):
        self.client.submit('chassis', self.drive)
        self.graph.tick()
        self.emit(p.ACK, 'cmd=15;ok=1')
        self.emit(p.ACK, 'cmd=13;ok=1')
        self.graph.tick()
        self.assertEqual(len(self.graph.sent), 1)
        self.assertTrue(self.client.state()['busy'])

    def test_loss_while_moving_stops_once_and_latches(self):
        self.move()
        self.interlock(permit=False)
        self.graph.tick()
        self.graph.tick()
        self.assertEqual([k for k, _ in self.graph.calls], [p.READY, p.STOP])
        self.ns += 1_000_000
        self.interlock(chassis_stopped=True)
        self.graph.tick()
        self.assertEqual(self.client.phase, 'fault')
        with self.assertRaises(ValueError):
            self.client.submit('chassis', self.drive)

    def test_gun_uses_live_session_and_operator_confirmation(self):
        self.state(needs_initial_check=True, ready=False)
        self.client.submit('initialize', self.confirm)
        self.state(needs_initial_check=False, ready=True)
        self.graph.tick()
        with self.assertRaises(ValueError):
            self.client.submit('trigger', self.confirm)
        self.fire_position()
        for bad in [False, 1, 'true']:
            with self.assertRaises(ValueError):
                self.client.submit('trigger', dict(operator_confirmed=bad))
        self.client.submit('trigger', self.confirm)
        self.state(phase=5, trigger=True, ready=False, request_id=1)
        self.graph.tick()
        with self.assertRaises(ValueError):
            self.client.submit('trigger', self.confirm)
        self.state(trigger=False)
        self.graph.tick()
        self.assertTrue(self.client.state()['busy'])
        self.interlock(arm_at_point=False, tool_clear=True)
        self.client.submit('confirm', self.confirm)
        self.state(phase=6, ready=True)
        self.graph.tick()
        self.assertFalse(self.client.state()['busy'])
        self.assertEqual([(k, m.operation, m.session_id, m.request_id, m.target) for k, m in self.graph.calls],
                         [(p.BIND, n, 808, i, 'trigger_only') for n, i in [(4, 0), (1, 1), (2, 1)]])

    def test_wrong_actor_or_expired_gun_never_retries(self):
        self.fire_position()
        self.graph.clients[p.SITE] = [(p.BIND, ['robot_interfaces/srv/Bind'])]
        self.no_write()
        self.graph.clients.clear()
        self.client.submit('trigger', self.confirm)
        self.ns += 2_000_000_000
        self.graph.tick()
        self.graph.tick()
        self.assertEqual(self.client.phase, 'fault')
        self.assertEqual(len(self.graph.calls), 1)

    def test_manual_stop_never_triggers_a_motion_bit(self):
        with self.assertRaises(ValueError):
            self.client.submit('chassis_stop', {})
        self.move()
        self.client.submit('chassis_stop', {})
        self.assertEqual(self.graph.calls[-1][0], p.STOP)
        self.assertEqual(len(self.graph.sent), 3)
        self.graph.tick()
        self.assertEqual(self.client.phase, 'stopping')
        self.ns += 10_000_000
        self.interlock(chassis_stopped=True)
        self.graph.tick()
        self.assertEqual(self.client.phase, 'fault')

    def test_fault_ack_matches_id_and_requires_new_initialization(self):
        self.state(phase=4, request_id=47, ready=False)
        self.client.submit('acknowledge', self.confirm)
        req = self.graph.calls[-1][1]
        self.assertEqual((req.operation, req.request_id), (3, 47))
        self.state(phase=0, needs_initial_check=True)
        self.graph.tick()
        self.assertFalse(self.client.state()['reasons']['initialize'])
        self.assertTrue(self.client.state()['reasons']['trigger'])

    def test_hardware_requires_matching_completed_cycle_not_trigger_low(self):
        self.fire_position()
        self.state(mode='hardware', trigger_only=False, chassis_stopped=True,
                   arm_at_point=True, permit=True)
        self.client.submit('trigger', self.confirm)
        self.state(phase=1, request_id=1, ready=False)
        self.graph.tick()
        self.assertTrue(self.client.state()['busy'])
        self.state(phase=2, trigger=False, busy=True)
        self.graph.tick()
        self.assertTrue(self.client.state()['busy'])
        self.state(phase=3, trigger=False, busy=False, done=True)
        self.graph.tick()
        self.assertFalse(self.client.state()['busy'])
        self.assertTrue(self.client.state()['reasons']['trigger'])

    def test_humble_single_argument_and_replayed_interlock(self):
        self.ns += 100_000_000
        self.graph.listeners[p.STATUS](Object(data='CONNECTED'))
        self.assertFalse(self.client.state()['reasons']['chassis'])
        self.ns += 1_000_000
        self.graph.listeners[p.INTERLOCK](Object(data=json.dumps(dict(self.site, sample_ns='1000000000'))))
        self.no_write()
