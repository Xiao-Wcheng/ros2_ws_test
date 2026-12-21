"""Exercise motion and reset acknowledgements without ROS, Gazebo or a clock."""
import importlib.util
from concurrent.futures import Future
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


class FakeNode:
    pitch = 0.15

    def __init__(self, name):
        self.declare_parameter = Mock(return_value=SimpleNamespace(value=self.pitch))
        self.create_client = Mock()
        self.create_service = Mock()
        self.create_subscription = Mock()
        self.create_publisher = Mock()
        self.create_timer = Mock()
        self.destroy_node = Mock()
        self.get_logger = Mock()
        self.get_clock = Mock()


def load_bridge():
    scripts = Path(__file__).resolve().parents[1] / 'scripts'
    spec = importlib.util.spec_from_file_location(
        '_motion_bridge_test', scripts / 'gazebo_motion_bridge.py')
    module = importlib.util.module_from_spec(spec)
    stubs = {name: Mock() for name in (
        'rclpy', 'rclpy.node', 'rclpy.callback_groups', 'rclpy.executors', 'rclpy.qos',
        'robot_interfaces.msg', 'gazebo_msgs.srv', 'geometry_msgs.msg',
        'nav_msgs.msg', 'sensor_msgs.msg', 'std_msgs.msg', 'std_srvs.srv', 'tf2_ros')}
    stubs['rclpy.node'].Node = FakeNode
    with patch.dict(sys.modules, stubs), patch.object(sys, 'path', [str(scripts), *sys.path]):
        spec.loader.exec_module(module)
    return module


def reply(success):
    future = Future()
    future.set_result(SimpleNamespace(success=success))
    return future


class MotionBridgeTests(unittest.TestCase):
    def setUp(self):
        self.bridge = load_bridge()
        self.node = self.bridge.GazeboMotionBridge()
        self.node.safety_stop_enabled = False
        self.node.stop_event.wait = Mock(return_value=False)
        self.client = self.node.set_state_client
        self.bridge.SetEntityState.Request.side_effect = Mock

    def test_motion_stops_at_last_acknowledged_pose(self):
        node = self.node
        node.is_moving, node.active_direction = True, '+X'
        observed = []

        def submit(request):
            observed.append((node.x, node.current_vx))
            return reply(len(observed) == 1)

        self.client.call_async.side_effect = submit
        node.motion_thread(0.1, 0.0, 1.0)  # three increments
        self.assertEqual(len(observed), 2)
        self.assertEqual(observed[0], (node.initial_x, 0.0))
        self.assertAlmostEqual(node.x, node.initial_x + 0.1 / 3)
        self.assertEqual(observed[1][0], node.x)
        self.assertFalse(node.is_moving)
        self.assertIsNone(node.active_direction)
        self.assertEqual((node.current_vx, node.current_vy), (0.0, 0.0))
        node.publish_odom_and_tf()
        odom = node.odom_publisher.publish.call_args.args[0]
        self.assertAlmostEqual(odom.pose.pose.position.x, 0.1 / 3)
        tf = node.tf_broadcaster.sendTransform.call_args.args[0]
        self.assertAlmostEqual(tf.transform.translation.x, 0.1 / 3)

    def test_target_is_sent_only_once(self):
        self.client.call_async.return_value = reply(True)
        self.node.motion_thread(0.0, -0.1, 1.0)
        positions = [call.args[0].state.pose.position.y
                     for call in self.client.call_async.call_args_list]
        self.assertEqual(len(positions), 3)
        self.assertEqual(positions.count(self.node.initial_y - 0.1), 1)
        self.assertEqual(self.node.y, positions[-1])

    def test_scan_stop_prevents_next_increment(self):
        node = self.node
        node.active_direction = '+X'
        node.motion_is_safe = Mock(side_effect=[
            (True, 'clear', None), (True, 'clear', None), (False, 'obstacle', 0.01)])
        self.client.call_async.return_value = reply(True)
        node.motion_thread(0.1, 0.0, 1.0)
        self.client.call_async.assert_called_once()
        self.assertTrue(node.safety_stop_latched)
        self.assertTrue(node.stop_event.is_set())
        self.assertAlmostEqual(node.x, node.initial_x + 0.1 / 3)

    def test_unavailable_service_does_not_advance_or_reset(self):
        self.client.service_is_ready.return_value = False
        self.node.x = 2.0
        self.node.motion_thread(0.1, 0.0, 1.0)
        self.assertEqual(self.node.x, 2.0)
        self.assertFalse(self.node.reset_callback(None, SimpleNamespace()).success)
        self.assertEqual(self.node.x, 2.0)
        self.client.call_async.assert_not_called()

    def test_reset_preserves_pose_and_latch_until_success(self):
        node = self.node
        node.x, node.y = 2.0, 3.0
        node.safety_stop_latched, node.blocked_direction = True, '+X'
        self.client.call_async.side_effect = [reply(False), reply(True)]
        self.assertFalse(node.reset_callback(None, SimpleNamespace()).success)
        self.assertEqual((node.x, node.y), (2.0, 3.0))
        self.assertTrue(node.safety_stop_latched)
        self.assertEqual(node.blocked_direction, '+X')
        self.assertTrue(node.reset_callback(None, SimpleNamespace()).success)
        self.assertEqual((node.x, node.y), (node.initial_x, node.initial_y))
        self.assertFalse(node.safety_stop_latched)

    def test_reset_failure_on_timeout_or_transport_error(self):
        self.node.x = 2.0
        self.node.pose_timeout_s = 0.01
        pending = Future()
        failed = Future()
        failed.set_exception(RuntimeError('response'))
        self.client.call_async.side_effect = [pending, failed, RuntimeError('send')]
        for _ in range(3):
            self.assertFalse(self.node.reset_callback(None, SimpleNamespace()).success)
            self.assertEqual(self.node.x, 2.0)
        self.assertTrue(pending.cancelled())

    def test_reset_response_can_run_while_reset_service_waits(self):
        group = self.node.create_client.call_args.kwargs.get('callback_group')
        self.assertIsNotNone(group)
        self.assertIsNot(group, self.node.create_service.call_args.kwargs.get('callback_group'))
        self.node.motion_worker = Mock()
        with patch.object(self.bridge, 'GazeboMotionBridge', return_value=self.node):
            self.bridge.main()
        self.node.motion_worker.join.assert_called_once()
        self.node.destroy_node.assert_called_once()
        self.assertGreaterEqual(self.bridge.MultiThreadedExecutor.call_args.kwargs['num_threads'], 2)

    def test_pitch_drives_lateral_distance_and_rejects_invalid_values(self):
        with patch.object(FakeNode, 'pitch', 0.20):
            node = self.bridge.GazeboMotionBridge()
        node.declare_parameter.assert_any_call('rebar_pitch_m', 0.15)
        node.start_motion = Mock()
        node.command_callback(SimpleNamespace(cmd=8, value=0))
        self.assertAlmostEqual(node.start_motion.call_args.kwargs['dx'], 0.60)
        for pitch in (0.0, -0.1, float('inf'), float('nan')):
            with patch.object(FakeNode, 'pitch', pitch), self.assertRaises(ValueError):
                self.bridge.GazeboMotionBridge()
