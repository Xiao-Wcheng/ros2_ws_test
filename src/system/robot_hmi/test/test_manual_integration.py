"""Round-trip Studio bench payloads through generated ROS types without a node."""
import json
import math
from pathlib import Path
import sys
from unittest import TestCase, skipUnless

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from manual_bench import ManualBench  # noqa: E402

try:
    from rclpy.serialization import deserialize_message, serialize_message
    from robot_interfaces.msg import ChassisCommand
    from robot_interfaces.srv import Bind
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
except ModuleNotFoundError as exc:
    if exc.name not in ('rclpy', 'sensor_msgs', 'std_msgs', 'robot_interfaces'):
        raise
    HAS_ROS = False
else:
    HAS_ROS = True


def wire(msg):
    return deserialize_message(serialize_message(msg), type(msg))


@skipUnless(HAS_ROS, 'Requires ROS 2 and the built robot_interfaces package')
class ManualWireTest(TestCase):
    def setUp(self):
        self.now = 0.
        self.bench = ManualBench(clock=lambda: self.now)
        self.send('begin')
        self.initial = self.send('initialize', operator_confirmed=True)['request']

    def send(self, action, **fields):
        reply = self.bench.submit(dict(target='bench', action=action,
                                       revision=self.bench.state()['revision'], **fields))
        self.assertTrue(reply['hardware_locked'])
        # Exercise the same JSON boundary as the browser's exchange inspector.
        return json.loads(json.dumps(reply['exchange'], allow_nan=False))

    def test_chassis_settings_trigger_ack_and_completion(self):
        for direction, codes, axis in [('forward', (12, 14, 10), 'longitudinal'),
                                       ('back', (12, 14, 11), 'longitudinal'),
                                       ('left', (13, 15, 8), 'horizontal'),
                                       ('right', (13, 15, 9), 'horizontal')]:
            with self.subTest(direction=direction):
                amount = 3 if axis == 'horizontal' else 75
                step = self.send('chassis', direction=direction, amount=amount, speed=20)
                messages = [wire(ChassisCommand(**m)) for m in step['commands']]
                self.assertEqual([(m.cmd, m.value, m.request_id) for m in messages],
                                 list(zip(codes, (float(amount), 20., 0.), (0, 0, 0))))
                self.assertEqual([wire(String(data=ack)).data for ack in step['acks']],
                                 [f'cmd={code};ok=1' for code in codes])
                self.assertIsNone(step['complete'])
                self.now += 60
                complete = self.bench.state()['exchange']['complete']
                self.assertEqual(wire(String(data=complete)).data, axis)

    def test_each_axis_moves_in_both_directions_in_radians(self):
        expected = [0.] * 6
        for joint in range(1, 7):
            for delta in (1., -.5):
                with self.subTest(joint=joint, delta=delta):
                    move = self.send('arm', joint=joint, delta_deg=delta)
                    msg = wire(JointState(**move['movej']))
                    expected[joint - 1] += delta
                    self.assertEqual(list(msg.name), [f'joint{i}' for i in range(1, 7)])
                    self.assertEqual(list(msg.position), list(map(math.radians, expected)))
                    self.assertFalse(msg.velocity or msg.effort or msg.header.frame_id)
                    self.now += 60

    def test_gun_uses_one_mock_session_and_requested_cycle(self):
        request = Bind.Request
        init = wire(request(**self.initial))
        self.assertEqual((init.operation, init.request_id), (request.INITIALIZE, 0))
        self.assertGreater(init.session_id, 0)
        for number in (1, 2):
            start = wire(request(**self.send('trigger', operator_confirmed=True)['request']))
            self.now += 60
            self.assertEqual(self.bench.state()['binding'], 'review')
            ack = wire(request(**self.send('confirm', operator_confirmed=True)['request']))
            self.assertEqual((start.operation, ack.operation), (request.START, request.CONFIRM))
            self.assertEqual((start.request_id, ack.request_id), (number, number))
            for msg in (init, start, ack):
                self.assertEqual(msg.target, 'mock_trigger_only')
                self.assertEqual(msg.session_id, init.session_id)
                self.assertTrue(msg.operator_confirmed)
