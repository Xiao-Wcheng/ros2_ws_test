"""Manual bench contract tests with plain Python objects and no device I/O."""
import math
from pathlib import Path
import sys
from unittest import TestCase

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import manual_protocol as protocol  # noqa: E402


class ManualProtocolTest(TestCase):
    def test_manual_sequence_per_direction(self):
        for direction, ids, axis in (
            ('forward', [12, 14, 10], 'longitudinal'),
            ('back', [12, 14, 11], 'longitudinal'),
            ('left', [13, 15, 8], 'horizontal'),
            ('right', [13, 15, 9], 'horizontal'),
        ):
            amount = 500 if axis == 'longitudinal' else 10
            commands = protocol.chassis_commands(direction, amount, 100)
            self.assertEqual(commands, [
                dict(cmd=ids[0], request_id=0, value=float(amount)),
                dict(cmd=ids[1], request_id=0, value=100.0),
                dict(cmd=ids[2], request_id=0, value=0.0),
            ])
            for command, expected in zip(commands, ids):
                self.assertIs(type(command['value']), float)
                self.assertTrue(protocol.chassis_ack(command, f'cmd={expected};ok=1'))
            self.assertTrue(protocol.chassis_complete(direction, axis))
            for wrong in (axis + ';id=1', axis + '\n', 'cmd=10;ok=1', None,
                          'horizontal' if axis == 'longitudinal' else 'longitudinal'):
                self.assertFalse(protocol.chassis_complete(direction, wrong))

    def test_wrong_ack_cannot_advance_a_step(self):
        first = protocol.chassis_commands('forward', 1, 1)[0]
        for invalid in ('cmd=12;ok=0', 'cmd=12;ok=1;id=0', 'cmd=12;ok=1\n',
                        'cmd=14;ok=1', 'cmd=012;ok=1', 'longitudinal', None):
            self.assertFalse(protocol.chassis_ack(first, invalid))
        for invalid in (None, {}, dict(first, request_id=1), dict(first, request_id=False)):
            self.assertFalse(protocol.chassis_ack(invalid, 'cmd=12;ok=1'))
        for reserved in (6, 7, 23):
            self.assertFalse(protocol.chassis_ack(dict(first, cmd=reserved),
                                                   f'cmd={reserved};ok=1'))

    def test_invalid_setpoints_do_not_coerce(self):
        for bad in ('up', 'stop', 'trigger', None, 10, ['left']):
            with self.assertRaises(ValueError):
                protocol.chassis_commands(bad, 1, 1)
        for bad in (True, -1, 0, 1.0, '1', math.inf, math.nan, None, 501):
            with self.assertRaises(ValueError):
                protocol.chassis_commands('forward', bad, 10)
            with self.assertRaises(ValueError):
                protocol.chassis_commands('right', 1, bad)
        with self.assertRaises(ValueError):
            protocol.chassis_commands('left', 11, 1)
        with self.assertRaises(ValueError):
            protocol.chassis_commands('back', 1, 101)

    def test_single_axis_radian_target_keeps_joint_order_and_original_sample(self):
        current = [1, -2, 3, -4, 5, -6]
        for axis in range(1, 7):
            for delta in (0.1, -0.5, 1, -2, 5):
                goal = current.copy()
                goal[axis - 1] += delta
                self.assertEqual(protocol.arm_command(current, axis, delta), {
                    'name': [f'joint{i}' for i in range(1, 7)],
                    'position': [math.radians(q) for q in goal],
                    'velocity': [], 'effort': [],
                })
                self.assertEqual(current, [1, -2, 3, -4, 5, -6])

    def test_reject_invalid_or_out_of_limit_joint_data(self):
        for sample in (None, [0]*5, [0]*7, [False]*6, ['0']*6, [math.nan]*6,
                       [math.inf]*6, [10**400]*6, [0, 0, 145, 0, 0, 0]):
            with self.assertRaises(ValueError):
                protocol.arm_command(sample, 1, 1)
        for joint, delta in ((0, 1), (7, 1), (True, 1), (1.0, 1), (1, False),
                             (1, 0), (1, '1'), (1, -3), (1, math.nan), (1, math.inf)):
            with self.assertRaises(ValueError):
                protocol.arm_command([0]*6, joint, delta)
        for axis, current, delta in ((1, -177, -1), (3, 144, 1), (6, 359, 1), (1, 178, -1)):
            q = [0]*6
            q[axis - 1] = current
            with self.assertRaisesRegex(ValueError, f'J{axis}'):
                protocol.arm_command(q, axis, delta)

    def test_binding_is_mock_only_and_requires_explicit_confirmation(self):
        last = 2**64 - 1
        for action, number, operation in (
            ('initialize', 0, 4), ('trigger', last, 1), ('confirm', last, 2)
        ):
            self.assertEqual(protocol.binding_request(action, last, number, True), {
                'target': 'mock_trigger_only', 'session_id': last, 'request_id': number,
                'operation': operation, 'operator_confirmed': True,
            })
            for flag in (False, 1, 'true', None):
                with self.assertRaises(ValueError):
                    protocol.binding_request(action, 1, number, flag)
            for invalid in (True, False, 1.0, -1, last+1, 1 if number == 0 else 0):
                with self.assertRaises(ValueError):
                    protocol.binding_request(action, 1, invalid, True)
        for invalid in (True, 0, 1.0, -1, last+1):
            with self.assertRaises(ValueError):
                protocol.binding_request('trigger', invalid, 1, True)
        for invalid in (1, 'trigger_only', 'reset', ['trigger']):
            with self.assertRaises(ValueError):
                protocol.binding_request(invalid, 1, 1, True)
