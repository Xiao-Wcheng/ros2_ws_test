"""Offline tests for Studio driver ownership. No ROS, child processes or devices."""
import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import devices
from telemetry import Telemetry


class DevicesTest(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.node = Mock()
        self.node.get_parameter.return_value.value = '/scan'
        self.node.count_publishers.return_value = 0
        self.node.get_node_names.return_value = []
        self.cache = Telemetry(devices.COLOR, 'base_footprint', lambda: self.now)
        self.spawn = Mock(side_effect=lambda *_args, **_kwargs: Mock(
            spec=['poll', 'send_signal', 'wait', 'kill'], **{'poll.return_value': None}))

        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.site = Path(folder.name) / 'site.yaml'
        self.config = {
            's7_plc_bridge': {'ros__parameters': {
                'plc_ip': '192.0.2.24', 'plc_rack': 0, 'plc_slot': 1}},
            'ydlidar_ros2_driver_node': {'ros__parameters': {
                'port': '/dev/studio-test-lidar', 'frame_id': 'laser_test'}},
            'real_executor': {'ros__parameters': {
                'laser_x_m': -.14, 'laser_y_m': 0., 'laser_yaw_rad': 3.14}},
        }
        self.site.write_text(json.dumps(self.config))
        self.binary = self.start_patch(patch.object(
            devices, 'binary', side_effect=lambda pkg, exe: f'/fake/{pkg}/{exe}'))
        self.char_device = self.start_patch(patch.object(Path, 'is_char_device', return_value=True))
        self.access = self.start_patch(patch.object(devices.os, 'access', return_value=True))
        self.manager = self.make_manager()

    def start_patch(self, patcher):
        self.addCleanup(patcher.stop)
        return patcher.start()

    def make_manager(self):
        # JSON is a YAML subset. Test the site profile independently of PyYAML.
        parser = SimpleNamespace(safe_load=json.loads, YAMLError=json.JSONDecodeError)
        with patch.dict(sys.modules, yaml=parser):
            return devices.Devices(self.node, self.cache, site=self.site,
                                   clock=lambda: self.now, spawn=self.spawn)

    def connect(self, key):
        self.manager.change(key, 'connect')
        return self.manager.children[key]

    def test_auto_camera_matches_before_spawn_and_forgets_on_disconnect(self):
        capture = self.manager.factory_capture = Mock()
        binding = {'camera': {'serial': '123456789012'}}
        capture.probe_camera.return_value = binding
        arm = self.manager.command('arm')
        self.assertIn('publish_vision_pose:=true', arm)
        self.assertIn('allow_motion:=false', arm)
        self.connect('camera')
        capture.probe_camera.assert_called_once_with()
        args = self.spawn.call_args[0][0]
        self.assertIn('serial_no:=_123456789012', args)
        self.assertIn('enable_infra2:=true', args)
        capture.bind_camera.assert_called_with(binding)
        self.assertFalse(self.manager.probing)
        self.manager.change('camera', 'disconnect')
        capture.bind_camera.assert_called_with(None)
        self.assertIsNone(self.manager.pose_serial)

    def test_failed_factory_probe_never_starts_a_camera(self):
        capture = self.manager.factory_capture = Mock()
        capture.probe_camera.side_effect = ValueError('基线不匹配')
        with self.assertRaisesRegex(ValueError, '基线'):
            self.connect('camera')
        self.assertFalse(self.manager.probing)
        self.assertIsNone(self.manager.pose_serial)
        self.spawn.assert_not_called()
        capture.bind_camera.assert_not_called()

    def test_camera_ownership_rechecked_after_metadata_read(self):
        capture = self.manager.factory_capture = Mock()

        def probe():
            with self.assertRaisesRegex(ValueError, '正在核对'):
                self.connect('camera')
            self.node.count_publishers.return_value = 1
            return {'camera': {'serial': '123456789012'}}

        capture.probe_camera.side_effect = probe
        with self.assertRaisesRegex(ValueError, '阻止重复'):
            self.connect('camera')
        self.spawn.assert_not_called()
        capture.bind_camera.assert_not_called()
        self.assertFalse(self.manager.probing)

    def test_verified_calibration_enables_read_only_poses_and_synchronized_ir(self):
        self.manager.pose_serial = '123456789012'
        arm = self.manager.command('arm')
        self.assertIn('allow_motion:=false', arm)
        self.assertIn('publish_vision_pose:=true', arm)
        camera = self.manager.command('camera')
        for token in ('serial_no:=_123456789012', 'enable_infra1:=true', 'enable_infra2:=true',
                      'depth_module.infra_profile:=640,480,30', 'depth_module.infra1_format:=Y8',
                      'depth_module.infra2_format:=Y8', 'enable_sync:=true', 'enable_depth:=false'):
            self.assertIn(token, camera)

    def test_four_fixed_commands_use_only_project_inputs(self):
        expected = {
            'arm': ['/fake/arm_control/arm_driver', '--ros-args', '-p', 'mode:=hardware',
                    '-p', 'allow_motion:=false', '-p', 'use_sim_time:=false',
                    '-p', f'arm_ip:={devices.ARM_IP}', '-p', f'tcp_port:={devices.ARM_PORT}'],
            'plc': ['/usr/bin/python3', '-B', str(devices.HERE / 'plc_monitor.py'),
                    '--ip', '192.0.2.24'],
            'camera': ['/fake/realsense2_camera/realsense2_camera_node', '--ros-args',
                       '-r', '__ns:=/camera', '-r', '__node:=camera', '-p', 'camera_name:=camera',
                       '-p', 'device_type:=d435i', '-p', 'enable_color:=true',
                       '-p', 'rgb_camera.color_profile:=1280,720,30',
                       '-p', 'enable_depth:=false', '-p', 'enable_gyro:=false',
                       '-p', 'enable_accel:=false', '-p', 'publish_tf:=false'],
            'scan': ['/fake/ydlidar_ros2_driver/ydlidar_ros2_driver_node', '--ros-args',
                     '--params-file', str(self.site), '-r', 'scan:=/studio/scan_raw',
                     '-r', 'point_cloud:=/studio/point_cloud', '-r', 'start_scan:=/studio/start_scan',
                     '-r', 'stop_scan:=/studio/stop_scan'],
        }
        self.spawn.assert_not_called()
        self.assertEqual(self.manager.mount, (-.14, 0., 3.14))
        self.assertEqual(self.manager.frame, 'laser_test')
        for key, args in expected.items():
            with self.subTest(key=key):
                self.connect(key)
                self.spawn.assert_called_with(args, stdin=subprocess.DEVNULL, start_new_session=True)
                self.assertTrue(self.manager.owned(key))
                self.assertFalse(self.manager.view()[key]['ready'])
        self.assertEqual(self.spawn.call_count, 4)
        self.assertEqual(self.manager.view()['plc']['target'], '192.0.2.24:102')

    def test_invalid_commands_and_unavailable_hardware_do_not_spawn(self):
        self.config['s7_plc_bridge']['ros__parameters']['plc_slot'] = 2
        self.site.write_text(json.dumps(self.config))
        self.cache.image_topic = '/custom/rgb'
        self.manager = self.make_manager()
        self.char_device.return_value = False
        for key, action in [('plc', 'connect'), ('scan', 'connect'), ('camera', 'connect'),
                            ('arm', 'move'), ('unknown', 'connect')]:
            with self.subTest(key=key, action=action), self.assertRaises(ValueError):
                self.manager.change(key, action)
        self.char_device.return_value = True
        self.access.return_value = False
        with self.assertRaises(ValueError):
            self.connect('scan')
        self.binary.side_effect = ValueError('not installed')
        with self.assertRaises(ValueError):
            self.connect('arm')
        self.spawn.assert_not_called()

    def test_external_topic_or_node_blocks_connect_and_disconnect(self):
        for key, topic in [('arm', '/arm/joint_states'), ('arm', '/arm/status'),
                           ('scan', '/scan'), ('scan', '/scan_raw'), ('scan', '/studio/scan_raw'),
                           ('plc', '/plc_status'), ('plc', '/studio/plc_status'),
                           ('plc', '/studio/plc_trigger'),
                           ('camera', devices.COLOR)]:
            self.node.count_publishers.side_effect = lambda name: int(name == topic)
            with self.subTest(topic=topic):
                self.assertTrue(self.manager.view()[key]['external'])
                for action in ('connect', 'disconnect'):
                    with self.assertRaises(ValueError):
                        self.manager.change(key, action)
        self.node.count_publishers.side_effect = None
        for key, name in devices.NODES.items():
            self.node.get_node_names.return_value = [name]
            with self.subTest(node=name), self.assertRaises(ValueError):
                self.connect(key)
        self.manager.close()
        self.spawn.assert_not_called()

    def test_external_plc_feedback_is_visible_without_taking_ownership(self):
        self.node.count_publishers.side_effect = lambda name: int(name == '/plc_status')
        self.cache.put('plc', status='CONNECTED')
        row = self.manager.view()['plc']
        self.assertTrue(row['external'] and row['ready'])
        self.assertFalse(row['owned'])
        self.now += 6
        self.manager.tick()
        self.assertFalse(self.manager.view()['plc']['ready'])
        self.spawn.assert_not_called()

    def test_missing_site_configuration_never_uses_default_plc_or_serial(self):
        self.site.unlink()
        self.manager = self.make_manager()
        self.node.get_logger.return_value.warning.assert_called()
        for key in ('plc', 'scan'):
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.connect(key)
        self.spawn.assert_not_called()

    def test_duplicate_connect_and_pending_disconnect_are_rejected(self):
        child = self.connect('scan')
        with self.assertRaises(ValueError):
            self.connect('scan')
        self.cache.put('scan', points=[[1., 1.]])
        self.assertTrue(self.manager.view()['scan']['ready'])
        self.manager.change('scan', 'disconnect')
        self.assertFalse(self.manager.owned('scan'))
        self.assertFalse(self.cache.state()['scan']['fresh'])
        for action in ('connect', 'disconnect'):
            with self.assertRaises(ValueError):
                self.manager.change('scan', action)
        child.send_signal.assert_called_once_with(signal.SIGINT)
        child.poll.return_value = 0
        self.manager.tick()
        self.assertFalse(self.manager.view()['scan']['stopping'])
        self.assertFalse(self.manager.view()['scan']['error'])
        self.spawn.assert_called_once()

    def test_plc_session_clears_private_samples_on_disconnect_and_exit(self):
        for shutdown in ('disconnect', 'exit'):
            self.cache.put('binding', mode='observe', feedback_valid=True, trigger=True)
            child = self.connect('plc')
            self.assertTrue(self.cache.state()['plc']['local'])
            self.assertIsNone(self.cache.state()['binding']['trigger'])
            self.cache.put('plc', status='CONNECTED')
            self.cache.put('plc_trigger', trigger=True)
            self.assertIs(self.cache.state()['plc_trigger']['trigger'], True)
            if shutdown == 'disconnect':
                self.manager.change('plc', 'disconnect')
                self.assertIsNone(self.cache.state()['plc_trigger']['trigger'])
            child.poll.return_value = 0
            self.manager.tick()
            self.assertFalse(self.cache.state()['plc']['local'])
            self.assertIsNone(self.cache.state()['plc_trigger']['trigger'])

    def test_startup_requires_feedback_and_fault_is_not_connected(self):
        child = self.connect('plc')
        for state in ('DISCONNECTED', 'FAULT'):
            self.cache.put('plc', status=state)
            self.manager.tick()
            self.assertFalse(self.manager.view()['plc']['ready'])
        self.now += 19.9
        self.manager.tick()
        child.send_signal.assert_not_called()
        self.now += .2
        self.manager.tick()
        self.assertTrue(self.manager.view()['plc']['stopping'])
        child.send_signal.assert_called_once_with(signal.SIGINT)
        self.now += 4.1
        self.manager.tick()
        child.kill.assert_called_once()
        child.poll.return_value = -9
        self.manager.tick()
        self.assertIn('超时', self.manager.view()['plc']['error'])
        self.assertFalse(self.manager.owned('plc'))
        self.spawn.assert_called_once()

    def test_missing_feedback_after_connection_has_separate_deadline(self):
        child = self.connect('camera')
        self.now += 16
        self.cache.put('camera', jpeg=b'frame')
        self.manager.tick()
        self.assertTrue(self.manager.view()['camera']['ready'])
        self.now += 11.9
        self.manager.tick()
        self.assertFalse(self.manager.view()['camera']['ready'])
        child.send_signal.assert_not_called()
        self.now += .2
        self.manager.tick()
        child.send_signal.assert_called_once_with(signal.SIGINT)
        self.assertIsNone(self.cache.frame())
        self.spawn.assert_called_once()

    def test_arm_requires_matching_hardware_feedback_and_clears_after_exit(self):
        status = 'mode=hardware moving=0 armed=0 fault=0 controller_busy=0 state=idle'
        self.cache.put('status', text=status, source='old')
        self.cache.put('arm', q=[0.] * 6, source='old')
        child = self.connect('arm')
        self.assertFalse(self.manager.view()['arm']['ready'])
        self.cache.put('arm', q=[.1] * 6, source='new')
        self.cache.put('status', text=status, source='other')
        self.assertFalse(self.manager.view()['arm']['ready'])
        self.cache.put('status', text=status.replace('hardware', 'mock'), source='new')
        self.assertFalse(self.manager.view()['arm']['ready'])
        self.cache.put('status', text=status, source='new')
        self.assertTrue(self.manager.view()['arm']['ready'])
        child.poll.return_value = 1
        self.manager.tick()
        self.assertIsNone(self.cache.state()['arm']['status'])
        self.assertFalse(self.manager.owned('arm'))
        self.assertTrue(self.manager.view()['arm']['error'])
        child.send_signal.assert_not_called()
        self.spawn.assert_called_once()

    def test_spawn_error_leaves_device_available_for_manual_retry(self):
        self.spawn.side_effect = OSError('permission denied')
        with self.assertRaises(ValueError):
            self.connect('arm')
        self.assertFalse(self.manager.owned('arm'))
        self.spawn.side_effect = None
        self.connect('arm')
        self.assertTrue(self.manager.owned('arm'))

    def test_close_only_signals_owned_children_and_reaps_stuck_process(self):
        self.node.get_node_names.return_value = ['s7_plc_bridge']
        first = self.connect('camera')
        second = self.connect('arm')
        self.manager.change('camera', 'disconnect')
        second.wait.side_effect = [subprocess.TimeoutExpired('arm_driver', 3), -9]
        self.manager.close()
        self.manager.close()
        first.send_signal.assert_called_once_with(signal.SIGINT)
        first.wait.assert_called_once_with(timeout=3)
        first.kill.assert_not_called()
        second.send_signal.assert_called_once_with(signal.SIGINT)
        second.kill.assert_called_once()
        self.assertEqual(second.wait.call_args_list, [call(timeout=3), call()])
        self.assertFalse(self.manager.children)
        with self.assertRaises(ValueError):
            self.connect('camera')
        self.assertEqual(self.spawn.call_count, 2)


if __name__ == '__main__':
    unittest.main()
