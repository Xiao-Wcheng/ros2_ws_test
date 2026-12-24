"""RealArm offline protocol tests. There is no rclpy import or physical driver."""
from concurrent.futures import Future
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real_arm import RealArm
from telemetry import Telemetry


IDLE = 'mode=hardware moving=0 armed=0 fault=0 controller_busy=0 state='
ARMED = IDLE.replace('armed=0', 'armed=1') + 'enabled for one target'
MOVING = IDLE.replace('moving=0', 'moving=1') + 'in progress'
FIELDS = {'joint': 3, 'delta_deg': -1.}


def endpoint(name, gid):
    return NS(node_name=name, node_namespace='/', endpoint_gid=bytes([gid]))


class RealArmTest(unittest.TestCase):
    def setUp(self):
        self.t = 10.
        self.cache = Telemetry('', 'base', lambda: self.t)
        self.cache.devices = NS(owned=lambda _: False)
        self.src = (b's', b'j')
        self.inputs = {'/arm/status': [endpoint('arm', 115)],
                       '/arm/joint_states': [endpoint('arm', 106)],
                       '/arm/interlock': [endpoint('site_interlock', 11)], '/arm/movej': []}
        self.outputs = {'/arm/movej': [endpoint('arm', 4)], '/arm/interlock': [endpoint('arm', 5)]}
        self.node = n = Mock()
        self.pub = Mock()
        self.pub.get_subscription_count.return_value = 1
        self.enable, self.stop = Mock(), Mock()
        for service in (self.enable, self.stop):
            service.service_is_ready.return_value = True
            service.call_async.return_value = Future()
        n.create_client.side_effect = [self.enable, self.stop]
        n.get_name.return_value = 'studio_viewer'
        n.get_namespace.return_value = '/'
        n.get_parameter.return_value.value = False
        n.get_node_names_and_namespaces.return_value = [('arm', '/'), ('studio_viewer', '/')]
        n.get_publishers_info_by_topic.side_effect = self.inputs.get
        n.get_subscriptions_info_by_topic.side_effect = self.outputs.get
        n.get_service_names_and_types_by_node.side_effect = lambda name, ns: [
            ('/arm/enable', ['std_srvs/srv/SetBool']),
            ('/arm/stop', ['std_srvs/srv/Trigger'])] if name == 'arm' else []
        n.get_clock.return_value.now.return_value.to_msg.return_value = NS(sec=10, nanosec=42)
        n.create_publisher.return_value = self.pub
        n.destroy_publisher.side_effect = lambda _: self.inputs['/arm/movej'].clear()
        def joint(**kwargs):
            return NS(header=NS(frame_id=''), **kwargs)
        service = NS(Request=NS)
        self.arm = RealArm(n, self.cache, clock=lambda: self.t, types=(joint, NS, service, service))
        self.tick = n.create_timer.call_args.args[1]
        self.heartbeat = n.create_subscription.call_args.args[2]
        self.feedback()

    def feedback(self, text=IDLE+'idle', q=None):
        self.cache.put('arm', source=self.src, q=q or [0.]*6)
        self.cache.put('status', source=self.src, text=text)

    def ready(self):
        for _ in range(2):
            self.t += .05
            self.heartbeat(NS(data=True))
        state = self.arm.state()
        self.assertEqual(state['reasons']['arm'], '')
        return state['token']

    def request_enable(self):
        self.ready()
        self.arm.submit('arm', FIELDS)
        self.tick()
        self.enable.call_async.assert_not_called()
        self.inputs['/arm/movej'].append(endpoint('studio_viewer', 14))
        self.pub.get_subscription_count.return_value = 0
        self.tick()
        self.enable.call_async.assert_not_called()
        self.pub.get_subscription_count.return_value = 1
        self.tick()
        self.enable.call_async.assert_called_once_with(NS(data=True))
        self.pub.publish.assert_not_called()

    def request_move(self):
        self.request_enable()
        self.enable.call_async.return_value.set_result(NS(success=True))
        self.tick()
        self.pub.publish.assert_not_called()
        self.t += .02
        self.feedback(ARMED)
        self.tick()
        self.pub.publish.assert_called_once()
        return self.pub.publish.call_args.args[0]

    def test_discovery_enable_publish_and_feedback(self):
        msg = self.request_move()
        self.assertEqual(msg.header.stamp, NS(sec=10, nanosec=42))
        self.assertEqual(msg.name, [f'joint{i}' for i in range(1, 7)])
        self.assertEqual(msg.position, [0., 0., -math.pi/180, 0., 0., 0.])
        self.assertEqual(msg.effort, [])
        self.assertEqual(msg.velocity, [])
        self.feedback(MOVING)
        self.tick()
        self.assertTrue(self.arm.state()['busy'])
        with self.assertRaises(ValueError):
            self.arm.submit('arm', FIELDS)
        self.t += .1
        self.feedback(IDLE+'at target', msg.position)
        self.tick()
        self.pub.publish.assert_called_once()
        self.assertFalse(self.arm.state()['busy'])
        self.node.destroy_publisher.assert_called_once_with(self.pub)
        self.stop.call_async.assert_not_called()

    def test_external_permit_is_required_and_token_expires(self):
        for value in (False, True):
            self.heartbeat(NS(data=value))
            self.assertTrue(self.arm.state()['reasons']['arm'])
        token = self.ready()
        self.assertEqual(self.ready(), token)
        self.t += .55
        self.feedback()
        with self.assertRaises(ValueError):
            self.arm.submit('arm', FIELDS)
        self.assertNotEqual(self.ready(), token)
        self.inputs['/arm/interlock'] = [endpoint('other', 9)]
        self.heartbeat(NS(data=True))
        self.assertTrue(self.arm.state()['reasons']['arm'])
        self.node.create_publisher.assert_not_called()

    def test_refuse_unhealthy_or_busy_and_out_of_range(self):
        self.ready()
        for text in (IDLE.replace('hardware', 'mock')+'idle', MOVING, ARMED,
                     IDLE.replace('controller_busy=0', 'controller_busy=1')+'busy',
                     IDLE.replace('fault=0', 'fault=1')+'error'):
            self.feedback(text)
            state = self.arm.state()
            self.assertTrue(state['reasons']['arm'])
            if text == MOVING or text == ARMED or 'controller_busy=1' in text:
                self.assertTrue(state['busy'])
            with self.assertRaises(ValueError):
                self.arm.submit('arm', FIELDS)
        self.feedback(q=[0., 0., math.radians(145), 0., 0., 0.])
        self.arm.state()
        for fields in (dict(joint=3, delta_deg=.1), dict(joint=0, delta_deg=.5),
                       dict(FIELDS, speed=30), dict(joint=1, delta_deg=8)):
            with self.assertRaises(ValueError):
                self.arm.submit('arm', fields)
        self.node.create_publisher.assert_not_called()

    def test_duplicate_endpoints_ownership_and_stale_feedback(self):
        self.ready()
        for endpoints in [self.inputs['/arm/status'], self.inputs['/arm/interlock'],
                          self.inputs['/arm/movej'], self.outputs['/arm/movej']]:
            endpoints.append(endpoint('other', 12))
            self.assertTrue(self.arm.state()['reasons']['arm'])
            endpoints.pop()
        self.cache.devices.owned = lambda _: True
        self.assertTrue(self.arm.state()['reasons']['arm'])
        self.cache.devices.owned = lambda _: False
        self.t += .3
        self.assertTrue(self.arm.state()['reasons']['arm'])
        self.node.create_publisher.assert_not_called()

    def test_duplicate_writer_after_enable_cancels_without_publishing(self):
        self.request_enable()
        self.inputs['/arm/movej'].append(endpoint('other', 99))
        self.tick()
        self.stop.call_async.assert_called_once()
        self.pub.publish.assert_not_called()

    def test_withdrawal_and_late_reply_never_publish(self):
        self.request_enable()
        self.heartbeat(NS(data=False))
        self.tick()
        self.stop.call_async.assert_called_once()
        self.enable.call_async.return_value.set_result(NS(success=True))
        self.feedback(ARMED)
        self.tick()
        self.pub.publish.assert_not_called()
        self.t += 2.1
        self.tick()
        self.tick()
        self.stop.call_async.assert_called_once()
        self.assertTrue(self.arm.state()['busy'])
        with self.assertRaises(ValueError):
            self.arm.submit('arm', FIELDS)

    def test_stop_does_not_consume_another_drivers_target(self):
        with self.assertRaises(ValueError):
            self.arm.submit('arm_stop', {})
        self.request_move()
        self.heartbeat(NS(data=False))
        self.arm.submit('arm_stop', {})
        self.stop.call_async.assert_called_once_with(NS())
        self.stop.call_async.return_value.set_result(NS(success=True))
        self.tick()
        self.assertTrue(self.arm.state()['busy'])
        self.t += .03
        self.feedback(IDLE+'disarmed')
        self.tick()
        self.assertFalse(self.arm.state()['busy'])
        self.assertTrue(self.arm.state()['reasons']['arm'])

    def test_disconnect_or_restart_cannot_redirect_pending_command(self):
        self.request_enable()
        self.inputs['/arm/status'] = [endpoint('arm', 6)]
        self.tick()
        self.assertTrue(self.arm.state()['busy'])
        self.stop.call_async.assert_not_called()
        self.pub.publish.assert_not_called()

    def test_timeout_during_enable_sends_one_revocation(self):
        self.request_enable()
        self.t += 1.1
        self.tick()
        self.tick()
        self.stop.call_async.assert_called_once()
        self.pub.publish.assert_not_called()
