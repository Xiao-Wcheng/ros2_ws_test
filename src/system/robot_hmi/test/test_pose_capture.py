"""Synthetic, hardware-free coverage of the live D435i -> Base / Abc capture."""
from concurrent.futures import Future, ThreadPoolExecutor
import json
import math
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as Msg
import unittest
from unittest.mock import Mock, patch

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import pose_capture as pc
from telemetry import Telemetry

T = 10_000_000_000
MS = 1_000_000


def header(stamp, frame):
    sec, nanosec = divmod(stamp, 1_000_000_000)
    return Msg(stamp=Msg(sec=sec, nanosec=nanosec), frame_id=frame)


def arm(stamp, x, sign=1, frame='Base'):
    return Msg(header=header(stamp, frame), pose=Msg(
        position=Msg(x=x, y=0., z=.25),
        orientation=Msg(x=0., y=0., z=sign*math.sqrt(.5), w=sign*math.sqrt(.5))))


def sample():
    cfg = json.loads(pc.CONFIG.with_name('pose_calibration.example.json').read_text())
    eye = np.eye(3).tolist()
    offset = pc._matrix(*pc._pose(arm(T, .01), 'Base'))
    camera = cfg['camera']
    camera['serial'] = camera['rgb']['serial'] = '123456789012'
    camera['depth_scale_m'] = .001
    camera['depth_to_color_rotation_column_major'] = np.eye(3).ravel().tolist()
    camera['depth_to_color_translation_m'] = [.01, 0, 0]
    cfg['source_metadata']['depth_to_ir_left'].update(
        rotation_column_major=np.eye(3).ravel().tolist(), translation_m=[0, 0, 0])
    cfg['stereo'].update(baseline_m=.05, left_to_right=dict(rotation=eye, translation_m=[-.05, 0, 0]))
    gt = np.eye(4)
    gt[0, 3] = .08
    cfg.pop('T_F_C', None)
    cfg.update(verified=True, T_F_G=offset.tolist(), T_G_C=gt.tolist(), R_taught=eye)
    queues = {k: {} for k in pc.TOPICS}
    for i, key in enumerate(pc.IMAGE):
        color = key == 'color'
        w, h, c = (1280, 720, 3) if color else (640, 480, 1)
        fx = 900 if color else 400
        k = [[fx, 0, w/2], [0, fx, h/2], [0, 0, 1]]
        d = [0.] * 5
        if color:
            for stream in ('factory_rgb', 'rgb'):
                camera[stream].update(K=k, coeffs=d)
        else:
            cfg['stereo'][key].update(fx=fx, fy=fx, cx=w/2, cy=h/2, coeffs=d)
            camera['depth'].update(K=k, coeffs=d)
            cfg['source_metadata']['left_ir_intrinsics'].update(K=k, coeffs=d)
        stamp = T + i*MS
        frame = 'camera_' + ('color' if color else 'infra'+str(i)) + '_optical_frame'
        img = Msg(header=header(stamp, frame), encoding='rgb8' if color else 'mono8',
                  width=w, height=h, step=w*c+4, data=bytes([i+4]) * ((w*c+4)*h))
        info = Msg(header=header(stamp, frame), k=np.ravel(k), d=d, width=w, height=h,
                   p=[fx, 0, w/2, -fx*.05])
        if key == 'right':
            info.header.frame_id = 'camera_infra1_optical_frame'
        queues[key][stamp] = img
        queues[key+'_info'][stamp] = info
    for sign in (-1, 1):
        stamp = T + sign*25*MS
        queues['tool'][stamp] = arm(stamp, .4 + sign*.00005, sign)
        queues['offset'][stamp] = arm(stamp, .01, frame='Arm_Tip')
    return cfg, queues


class CaptureTest(unittest.TestCase):
    def setUp(self):
        self.cfg, self.q = sample()
        self.match = pc.synchronize(self.q)

    def test_incomplete_site_reports_only_pending_groups(self):
        cfg = dict(camera={'K': None}, stereo={'baseline_m': None}, R_taught=None,
                   source_metadata={'valid': True}, depth_settings={'valid': True})
        reason = pc._pending_reason(cfg)
        for label in ['相机参数', '示教姿态', '双目基线']:
            self.assertIn(label, reason)
        self.assertNotIn('深度设置', reason)
        cfg['stereo']['baseline_m'] = .05
        self.assertNotIn('双目基线', pc._pending_reason(cfg))
        with self.assertRaisesRegex(ValueError, '未核验'):
            pc._verified(cfg)

    def test_configuration_has_no_usable_default(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        path = Path(temp.name) / 'pose_calibration.json'
        with self.assertRaises(ValueError):
            pc.calibration(pc.CONFIG.with_name('pose_calibration.example.json'))
        path.write_text(json.dumps(self.cfg))
        self.assertEqual(pc.calibration(path), self.cfg)
        for patch_data in (dict(verified=False), dict(T_B_C=np.eye(4).tolist()),
                           dict(R_taught=np.diag([1, 1, -1]).tolist()), dict(tool='Arm_Tip')):
            path.write_text(json.dumps({**self.cfg, **patch_data}))
            with self.assertRaises(ValueError):
                pc.calibration(path)
        self.cfg['camera']['serial'] = 'DEMO-ONLY'
        path.write_text(json.dumps(self.cfg))
        with self.assertRaises(ValueError):
            pc.calibration(path)

    def test_flange_handeye_matches_tool_chain_with_rotated_offset(self):
        # Abc is rotated 90 degrees about X in the flange frame. The camera
        # is rotated about Y, and the sampled Base-to-Abc pose turns about Z.
        for offset in self.q['offset'].values():
            q = offset.pose.orientation
            q.x, q.z = q.z, 0.
        self.cfg['T_F_G'] = [[1, 0, 0, .01], [0, 0, -1, 0], [0, 1, 0, .25], [0, 0, 0, 1]]
        self.cfg['T_G_C'] = [[0, 0, 1, .01], [-1, 0, 0, -.21], [0, -1, 0, -.03], [0, 0, 0, 1]]
        tool_geo = pc.geometry(self.cfg, self.match)
        del self.cfg['T_G_C']
        self.cfg['T_F_C'] = [[0, 0, 1, .02], [0, 1, 0, .03], [-1, 0, 0, .04], [0, 0, 0, 1]]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'pose_calibration.json'
            path.write_text(json.dumps(self.cfg))
            loaded = pc.calibration(path)
        self.assertEqual(loaded, self.cfg)
        geo = pc.geometry(loaded, self.match)
        expected = [[1, 0, 0, .61], [0, 0, 1, .01], [0, -1, 0, .22], [0, 0, 0, 1]]
        np.testing.assert_allclose(geo['T_B_C'], expected, atol=1e-12, rtol=0)
        np.testing.assert_allclose(geo['T_B_C'], tool_geo['T_B_C'], atol=1e-12, rtol=0)
        self.assertEqual(geo['capture_state'], tool_geo['capture_state'])
        self.assertEqual((geo['frame'], geo['tool']), ('Base', 'Abc'))
        self.assertFalse(geo['physical_accuracy_verified'])
        with patch.object(self.match['after'][1].pose.position, 'x', .02), self.assertRaises(ValueError):
            pc.geometry(loaded, self.match)

    def test_handeye_requires_exactly_one_valid_verified_transform(self):
        gc = self.cfg.pop('T_G_C')
        fc = (np.array(self.cfg['T_F_G']) @ gc).tolist()
        cases = {
            'missing': {},
            'ambiguous': dict(T_F_C=fc, T_G_C=gc),
            'unverified': dict(T_F_C=fc, verified=False),
            'reflection': dict(T_F_C=np.diag([1, 1, -1, 1]).tolist()),
            'rotation only': dict(T_F_C=np.eye(3).tolist()),
            'invalid last row': dict(T_F_C=fc[:3] + [[0, 0, 1, 0]]),
        }
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'pose_calibration.json'
            for case, fields in cases.items():
                with self.subTest(case=case), self.assertRaises(ValueError):
                    path.write_text(json.dumps({**self.cfg, **fields}))
                    pc.calibration(path)

    def test_local_matrix_preview_does_not_install_unverified_capture(self):
        node = Mock()
        node.get_parameter.return_value.value = False
        cache = Telemetry(pc.IMAGE['color'], 'base')
        with tempfile.TemporaryDirectory() as tmp, patch.object(pc, 'CONFIG', Path(tmp) / 'pose_calibration.json'):
            cfg = dict(self.cfg, verified=False)
            cfg['T_F_C'] = (np.array(cfg['T_F_G']) @ cfg.pop('T_G_C')).tolist()
            pc.CONFIG.write_text(json.dumps(cfg))
            pc.install(node, cache, Mock(), Mock())
            self.assertEqual(cache.handeye, dict(reference='T_F_C', matrix=cfg['T_F_C'], unit='m'))
            node.create_subscription.assert_not_called()
            with self.assertRaisesRegex(ValueError, '待核验'):
                cache.capture_pose_scene()
            pc.CONFIG.write_text(json.dumps(dict(cfg, translation_unit='mm')))
            self.assertIsNone(pc.load_site(cache))
            self.assertIsNone(cache.handeye)

    def test_color_only_when_unconfigured(self):
        node = Mock()
        node.get_parameter.return_value.value = False
        cache = Telemetry(pc.IMAGE['color'], 'base')
        with patch.object(pc, 'CONFIG', Path('missing.json')):
            pc.install(node, cache, Mock(), Mock())
        node.create_subscription.assert_not_called()
        with self.assertRaisesRegex(ValueError, '标定'):
            cache.capture_pose_scene()

    def test_exposure_interpolation_and_noncommutative_transform(self):
        geo = pc.geometry(self.cfg, self.match)
        self.assertEqual(geo['capture_state']['stamp_ns'], T)
        self.assertEqual(geo['capture_state']['arm_after_ns'], T+25*MS)
        np.testing.assert_allclose(np.array(geo['T_B_C'])[:3, 3], [.4, .08, .25], atol=1e-10)
        self.assertEqual((geo['frame'], geo['tool']), ('Base', 'Abc'))
        self.assertFalse(geo['physical_accuracy_verified'])

    def test_lossless_padded_mono_and_rgb(self):
        import cv2
        data = pc.encode(self.cfg, self.match)
        self.assertEqual(set(data), {'geometry.json', 'left_ir.png', 'right_ir.png', 'rgb.png'})
        for i, file in enumerate(('rgb.png', 'left_ir.png', 'right_ir.png')):
            image = cv2.imdecode(np.frombuffer(data[file], np.uint8), cv2.IMREAD_UNCHANGED)
            self.assertEqual(image.shape, (480, 640) if i else (720, 1280, 3))
            self.assertTrue((image == i+4).all())

    def test_missing_camera_info_unmatched_offset_and_bad_timing(self):
        for field in pc.TOPICS:
            self.assertIsNone(pc.synchronize({**self.q, field: {}}))
        for field, timestamp in [('right', T+20*MS), ('left_info', T-100*MS),
                                 ('offset', T+20*MS), ('tool', T+60*MS)]:
            q = {**self.q, field: {timestamp: None}}
            if field == 'right':
                q['right_info'] = {timestamp: None}
            self.assertIsNone(pc.synchronize(q))

    def test_mismatch_is_rejected(self):
        for field, attr, value in [('left_info', 'k', [0.]*9), ('right_info', 'p', [0.]*12),
                                   ('right', 'encoding', '16UC1'), ('color', 'height', 360)]:
            with patch.object(self.match[field], attr, value), self.assertRaises(ValueError):
                pc.encode(self.cfg, self.match)
        tool, offset = self.match['after']
        for msg in [tool, offset]:
            with patch.object(msg.pose.position, 'x', .2), self.assertRaises(ValueError):
                pc.geometry(self.cfg, self.match)
            with patch.object(msg.header, 'frame_id', 'other'), self.assertRaises(ValueError):
                pc.geometry(self.cfg, self.match)

    def _capture(self):
        node, cache, client = Mock(), Mock(), Mock()
        cache.devices.owned.return_value = True
        cache.state.return_value = {'arm': {'fresh': True,
            'status': 'mode=hardware moving=0 armed=0 fault=0 controller_busy=0 state=idle'}}
        node.get_publishers_info_by_topic.side_effect = lambda t: [Msg(
            node_name='arm' if t.startswith('/arm/') else 'camera',
            node_namespace='/' if t.startswith('/arm/') else '/camera', endpoint_gid=b'pub')]
        node.get_clock.return_value.now.return_value.nanoseconds = T-50*MS
        client.service_is_ready.return_value = True
        cache.pose_capture = pc.Capture(node, cache, self.cfg, client, Mock())
        return node, cache, client, cache.pose_capture

    def test_preflight_observes_only_timestamps_and_never_requests_serial(self):
        node, cache, client, capture = self._capture()
        clock = node.get_clock.return_value.now.return_value
        clock.nanoseconds = T+50*MS
        with patch.object(pc, 'encode') as encoder:
            for key, q in self.q.items():
                if key != 'right':
                    capture.receive(key, next(iter(q.values())))
            status = pc.wrist_status(cache)
            self.assertFalse(status['ready'])
            self.assertIn('右红外图', status['reason'])
            capture.receive('right', self.match['right'])
            current = pc.wrist_status(cache)
            self.assertTrue(current['ready'])
            self.assertEqual(current['issues'], [])
            self.assertEqual(current['factory'], 'fixed')
            self.assertTrue(current['taught']['configured'])
            self.assertIsNone(capture.queues)
            self.assertTrue(all(isinstance(v, int) for v in capture.latest.values()))
            clock.nanoseconds += pc.MAX_AGE
            self.assertFalse(pc.wrist_status(cache)['ready'])
            encoder.assert_not_called()
            client.call_async.assert_not_called()

    def test_preflight_reports_disconnection_motion_ambiguous_topics_and_service(self):
        node, cache, client, capture = self._capture()
        cache.devices.owned.return_value = False
        status = pc.wrist_status(cache)
        self.assertFalse(status['ready'])
        self.assertEqual(len(status['issues']), 2)
        self.assertIn('D435i', status['reason'])
        self.assertIn('机械臂', status['issues'][1])
        node.get_publishers_info_by_topic.assert_not_called()
        cache.devices.owned.return_value = True
        cache.state.return_value['arm']['status'] = 'mode=hardware moving=1 armed=0 fault=0 controller_busy=0 '
        self.assertIn('停稳', pc.wrist_status(cache)['reason'])
        with self.assertRaisesRegex(ValueError, '停稳'):
            capture.capture()
        cache.state.return_value['arm']['status'] = 'mode=hardware moving=0 armed=0 fault=0 controller_busy=0 '
        client.service_is_ready.return_value = False
        self.assertIn('设备信息', pc.wrist_status(cache)['reason'])
        node.get_publishers_info_by_topic.side_effect = lambda t: [Mock(), Mock()]
        self.assertIn('不唯一', pc.wrist_status(cache)['reason'])
        with self.assertRaisesRegex(ValueError, '不唯一'):
            capture.capture()
        node.get_publishers_info_by_topic.side_effect = RuntimeError('internal details')
        self.assertNotIn('internal details', pc.wrist_status(cache)['reason'])
        client.call_async.assert_not_called()

    def test_timeout_names_missing_streams_in_chinese(self):
        _, _, _, capture = self._capture()
        with patch.object(capture, '_check_serial'), patch.object(pc.time, 'monotonic', side_effect=[0, 3]):
            with self.assertRaisesRegex(ValueError, '缺少彩色图、左红外图、右红外图.*Abc'):
                capture.capture()
        self.assertIsNone(capture.queues)

    def test_capture_requires_new_ros_samples_and_correct_camera(self):
        node, cache, client, capture = self._capture()
        reply = Future()
        response = Msg(serial_number='wrong')
        reply.set_result(response)
        client.call_async.return_value = reply
        with self.assertRaisesRegex(ValueError, '序列号'):
            capture.capture()
        response.serial_number = self.cfg['camera']['serial']
        for key in self.q:
            for msg in self.q[key].values():
                capture.receive(key, msg)
        self.assertIsNone(capture.queues)
        with ThreadPoolExecutor(1) as executor:
            task = executor.submit(capture.capture)
            for _ in range(100):
                if capture.queues is not None:
                    break
                time.sleep(.005)
            self.assertIsNotNone(capture.queues)
            node.get_clock.return_value.now.return_value.nanoseconds = T+50*MS
            for key in self.q:
                for msg in self.q[key].values():
                    capture.receive(key, msg)
            self.assertEqual(json.loads(task.result()['geometry.json'])['capture_state']['stamp_ns'], T)
        self.assertIsNone(capture.queues)
        cache.devices.owned.return_value = False
        with self.assertRaisesRegex(ValueError, '连接'):
            capture.capture()
