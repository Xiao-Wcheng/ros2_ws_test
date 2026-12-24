"""Exercise motion and reset acknowledgements without ROS, Gazebo or a clock."""
import importlib.util
from concurrent.futures import Future
from pathlib import Path
import sys
import threading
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
        self.create_publisher = Mock(side_effect=lambda *_: Mock())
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
        'nav_msgs.msg', 'sensor_msgs.msg', 'trajectory_msgs.msg',
        'std_msgs.msg', 'std_srvs.srv', 'tf2_ros')}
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
        self.bridge.TransformStamped.side_effect = Mock

    def test_motion_stops_at_last_acknowledged_pose(self):
        node = self.node
        node.is_moving, node.active_direction = True, '+Y'
        observed = []

        def submit(request):
            observed.append((node.y, node.current_vy))
            return reply(len(observed) == 1)

        self.client.call_async.side_effect = submit
        node.motion_thread(0.0, 0.1, 1.0)  # three increments
        self.assertEqual(len(observed), 2)
        self.assertEqual(observed[0], (node.initial_y, 0.0))
        self.assertAlmostEqual(node.y, node.initial_y + 0.1 / 3)
        self.assertEqual(observed[1][0], node.y)
        self.assertFalse(node.is_moving)
        self.assertIsNone(node.active_direction)
        self.assertEqual((node.current_vx, node.current_vy), (0.0, 0.0))
        node.publish_odom_and_tf()
        odom = node.odom_publisher.publish.call_args.args[0]
        self.assertAlmostEqual(odom.pose.pose.position.y, 0.1 / 3)
        tf = node.tf_broadcaster.sendTransform.call_args.args[0]
        self.assertAlmostEqual(tf.transform.translation.y, 0.1 / 3)

    def test_rollers_follow_signed_distance_without_arm_commands(self):
        node = self.node
        node.trajectory_pub, node.chassis_pub = Mock(), Mock()
        self.client.call_async.return_value = reply(True)
        node.motion_thread(0.0, 0.1, 0.2)
        node.publish_odom_and_tf()
        frame = node.chassis_pub.publish.call_args.args[0]
        self.assertEqual(frame.name, ['J-lun1', 'J-lun2', 'J-lun3', 'J-lun4', 'J-DG1', 'J-qigang'])
        self.assertAlmostEqual(frame.position[0], -0.1/0.025101161)
        self.assertEqual(frame.position[:2], frame.position[2:4])
        self.assertAlmostEqual(frame.position[1], -4.0)
        self.assertEqual(frame.position[4:], [0.0, 0.0])
        trajectory = node.trajectory_pub.publish.call_args.args[0]
        self.assertEqual(trajectory.header.frame_id, 'base')
        self.assertEqual(trajectory.joint_names, frame.name)
        self.assertEqual(trajectory.points[0].positions, frame.position)

    def test_lateral_cycles_keep_the_feet_planted_in_world_coordinates(self):
        node = self.node
        self.assertAlmostEqual(node.initial_x, 0.3785)
        self.assertAlmostEqual(node.initial_z, 0.346251007)
        for sign in (1, -1):
            samples = []
            def submit(*args):
                samples.append((node.x, node.z, node.slide, node.extension))
                return True
            node.set_gazebo_pose = submit
            start = node.x
            node.motion_thread(sign * 0.45, 0.0, 0.05)
            self.assertAlmostEqual(node.x, start + sign * 0.45)
            self.assertEqual((node.slide, node.extension, node.z), (0., 0., node.initial_z))
            anchors = {round(x + slide, 6) for x, z, slide, ext in samples
                       if abs(z - node.initial_z - 0.024) < 1e-8}
            self.assertEqual(anchors, {round(start + sign * (i + .5) * .15, 6)
                                       for i in range(3)})
            for x, z, slide, ext in samples:
                self.assertLessEqual(abs(slide), 0.100001)
                if z > node.initial_z:
                    self.assertAlmostEqual(z - ext - 0.28095, 0.037)

    def test_unconfirmed_increment_cannot_lower_or_recentre_the_last_support(self):
        node = self.node
        def acknowledge(x, y, z, yaw):
            return x <= node.initial_x + .03001
        node.set_gazebo_pose = acknowledge
        node.motion_thread(0.15, 0.0, 0.05)
        self.assertAlmostEqual(node.x, node.initial_x + 0.03)
        self.assertAlmostEqual(node.z, node.initial_z + 0.024)
        self.assertAlmostEqual(node.slide, 0.045)
        # Feet remain on the 37 mm crown while the chassis is raised.
        self.assertAlmostEqual(node.extension, node.z - 0.28095 - 0.037)
        self.assertTrue(node.reset_callback(None, SimpleNamespace()).success)
        self.assertEqual((node.slide, node.extension, node.z), (0., 0., node.initial_z))
        self.assertFalse(node.transfer_held)

    def test_stopped_grid_transfer_requires_aligned_target_or_reset(self):
        node = self.node
        node.set_gazebo_pose = lambda x, *args: x <= node.initial_x + .03001
        node.motion_thread(.45, 0., .05)
        node.set_gazebo_pose = lambda *args: False
        self.assertFalse(node.reset_callback(None, SimpleNamespace()).success)
        with patch.object(self.bridge.threading, 'Thread') as worker:
            for cmd in (8, 9, 10, 11):
                node.command_callback(SimpleNamespace(cmd=cmd, value=0.))
            worker.assert_not_called()
            self.assertTrue(node.stop_event.is_set())
            self.assertAlmostEqual(node.slide, .045)
            self.assertEqual(node.extension, self.bridge.STROKE)
            node.command_callback(SimpleNamespace(cmd=13, value=2.8))
            node.command_callback(SimpleNamespace(cmd=8, value=0.))
            worker.return_value.start.assert_called_once()

    def test_resume_grid_transfer_keeps_feet_planted_until_first_rail(self):
        node = self.node
        for sign, remaining in ((1, .42000002), (-1, .12), (1, -.03), (-1, -.18)):
            with self.subTest(sign=sign, remaining=remaining):
                node.set_gazebo_pose = lambda *args: True
                self.assertTrue(node.reset_callback(None, SimpleNamespace()).success)
                node.stop_event.clear()
                node.set_gazebo_pose = lambda x, *args: abs(x - node.initial_x) <= .03001
                node.motion_thread(sign * .45, 0., .05)
                samples = []

                def record(*args):
                    samples.append((node.x - node.initial_x, node.slide, node.extension))
                    return True

                node.set_gazebo_pose = record
                node.motion_thread(sign * remaining, 0., .05)
                for x, slide, extension in samples:
                    if extension < self.bridge.STROKE:
                        self.assertAlmostEqual(x, sign * (.15 if remaining > 0 else 0.))
                        break
                    self.assertAlmostEqual(x + slide, sign * .075)
                else:
                    self.fail('No landing after resume')
                self.assertAlmostEqual(node.x - node.initial_x, sign * (.03 + remaining))
                self.assertEqual((node.slide, node.extension), (0., 0.))
                self.assertFalse(node.transfer_held)

    def test_fractional_detour_is_not_quantised_or_locked_to_grid(self):
        node = self.node
        node.set_gazebo_pose = lambda x, *args: x <= node.initial_x + .03001
        node.motion_thread(.225, 0., .05)
        self.assertFalse(node.transfer_held)
        node.set_gazebo_pose = lambda *args: True
        node.motion_thread(node.initial_x + .225 - node.x, 0., .05)
        node.motion_thread(0., .1, .05)
        self.assertAlmostEqual(node.x - node.initial_x, .225)
        self.assertAlmostEqual(node.y - node.initial_y, .1)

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
        node.active_direction = '+Y'
        node.motion_is_safe = Mock(side_effect=[
            (True, 'clear', None), (True, 'clear', None), (False, 'obstacle', 0.01)])
        self.client.call_async.return_value = reply(True)
        node.motion_thread(0.0, 0.1, 1.0)
        self.client.call_async.assert_called_once()
        self.assertTrue(node.safety_stop_latched)
        self.assertTrue(node.stop_event.is_set())
        self.assertAlmostEqual(node.y, node.initial_y + 0.1 / 3)

    def test_invalid_scan_cannot_refresh_or_clear_the_last_obstacle(self):
        node = self.node
        node.safety_stop_enabled = True
        scan = dict(ranges=[.36], angle_min=0., angle_increment=.01,
                    range_min=.08, range_max=8.)
        node.scan_callback(SimpleNamespace(**scan))
        self.assertEqual(node.motion_is_safe('+Y')[1], 'obstacle')
        stamp = node.latest_scan_monotonic
        for invalid in (
            {'ranges': []}, {'ranges': [float('nan'), -float('inf'), 0., 10.]},
            {'angle_increment': 0.}, {'angle_increment': float('nan')},
            {'angle_min': float('inf')}, {'range_min': 8.}, {'range_max': float('nan')},
        ):
            node.scan_callback(SimpleNamespace(**{**scan, **invalid}))
            self.assertEqual(node.latest_scan_monotonic, stamp)
            self.assertEqual(node.motion_is_safe('+Y')[1], 'obstacle')
        with patch.object(self.bridge.time, 'monotonic', return_value=stamp + 1):
            node.scan_callback(SimpleNamespace(**{**scan, 'ranges': []}))
            self.assertEqual(node.motion_is_safe('+Y')[1], 'scan_stale')
        node.scan_callback(SimpleNamespace(**{**scan, 'ranges': [float('inf')]}))
        self.assertEqual(node.motion_is_safe('+Y')[1], 'clear')

    def test_stop_waits_for_inflight_pose_and_publishes_final_odom(self):
        node = self.node
        node.stop_event = threading.Event()
        pending = Future()
        submitted = threading.Event()

        def send(request):
            submitted.set()
            return pending

        self.client.call_async.side_effect = send
        node.start_motion(0., .1, 1.)
        self.assertTrue(submitted.wait(1.))
        result = []
        worker = threading.Thread(target=lambda: result.append(
            node.stop_callback(None, SimpleNamespace())))
        worker.start()
        self.assertTrue(node.stop_event.wait(1.))
        pending.set_result(SimpleNamespace(success=True))
        worker.join(2.)
        self.assertTrue(result[0].success)
        self.assertFalse(node.motion_worker.is_alive())
        self.client.call_async.assert_called_once()
        odom = node.odom_publisher.publish.call_args.args[0]
        self.assertAlmostEqual(odom.pose.pose.position.y, .1 / 3)
        self.assertEqual(odom.twist.twist.linear.y, 0.)

    def test_stop_cannot_confirm_a_stuck_worker_or_unacknowledged_pose(self):
        node = self.node
        node.is_moving = True
        node.motion_worker = Mock()
        node.motion_worker.is_alive.return_value = True
        self.assertFalse(node.stop_callback(None, SimpleNamespace()).success)
        node.motion_worker.join.assert_called_once()
        node.motion_worker = None
        node.stop_event.clear()
        node.pose_timeout_s = .01
        self.client.call_async.return_value = Future()
        node.motion_thread(0., .1, 1.)
        self.assertFalse(node.stop_callback(None, SimpleNamespace()).success)
        self.client.call_async.return_value = reply(True)
        self.assertTrue(node.reset_callback(None, SimpleNamespace()).success)
        self.assertTrue(node.stop_callback(None, SimpleNamespace()).success)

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
