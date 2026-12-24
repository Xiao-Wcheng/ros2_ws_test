"""Synthetic capture through the Studio API, transport and RebarPose scene reader."""
from email.message import Message
from io import BytesIO
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent), str(HERE.parents[2] / 'perception')]
import pose_capture
from telemetry import Telemetry
from robot_vision import rebarpose_worker as worker
from test_pose_capture import MS, T, arm, sample
import vision


class PoseBridgeTest(TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        root = Path(folder.name)
        with patch.dict(os.environ, G_ROBOT_MODELS=str(root), G_ROBOT_REBARPOSE=''):
            self.api = vision.Vision()
        self.api.active = self.api.builtin = 'pose'
        self.api.session = Mock()
        self.api.session.proc.poll.return_value = None
        self.api.session.info = {}
        self.api.session.providers = []
        self.api.pipeline = SimpleNamespace(info={'kind': 'rebarpose', 'id': self.api.active})
        self.cache = Mock()
        cfg, messages = sample()
        self.parts = pose_capture.encode(cfg, pose_capture.synchronize(messages))
        self.cache.capture_pose_scene.return_value = self.parts
        (root / 'models').mkdir()
        (root / 'models/foundationstereo.onnx').touch()
        guards = [{k: char * 64 for k in [*self.parts, 'T_B_C']} for char in '12']
        (root / 'scene_guards.json').write_text(json.dumps(guards))

        def inputs(directory):
            self.assertEqual({p.name: p.read_bytes() for p in directory.iterdir()}, self.parts)
            return (None, None, None, json.loads((directory / 'geometry.json').read_bytes()), {}, False)

        self.pipeline = SimpleNamespace(HERE=root, inputs=Mock(side_effect=inputs))

    def post(self, payload=b'', source='ros6'):
        headers = Message()
        headers['Content-Type'] = 'application/json'
        headers['Content-Length'] = str(len(payload))
        url = '/api/vision/detect?source=' + source + '&id=pose'
        return self.api.handle('POST', url, headers, BytesIO(payload), self.cache)

    def teach(self, data, mime='application/json', extra=0):
        payload = json.dumps(data).encode()
        headers = Message()
        headers['Content-Type'] = mime
        headers['Content-Length'] = str(len(payload) + extra)
        return self.api.handle('POST', '/api/vision/taught', headers, BytesIO(payload), self.cache)

    def test_teach_from_arm_only_updates_site_and_status_without_camera_or_inference(self):
        cfg, messages = sample()
        cfg['T_F_C'] = (np.array(cfg['T_F_G']) @ cfg.pop('T_G_C')).tolist()
        cfg.update(camera_binding='match_factory', reference_confirmed=True, verified=False)
        cfg['camera']['serial'] = cfg['camera']['rgb']['serial'] = None
        path = self.api.path / 'pose_calibration.json'
        path.write_text(json.dumps(cfg))
        self.cache = Telemetry(pose_capture.IMAGE['color'], 'base', clock=lambda: 10.)
        self.cache.devices = Mock()
        self.cache.devices.owned.side_effect = lambda key: key == 'arm'
        self.cache.put('arm', source='arm', q=[0.] * 6)
        self.cache.put('status', source='arm',
                       text='mode=hardware moving=0 armed=0 fault=0 controller_busy=0 state=idle')
        node = Mock()
        node.get_publishers_info_by_topic.return_value = [
            SimpleNamespace(node_name='arm', node_namespace='/', endpoint_gid=b'driver')]
        clock = node.get_clock.return_value.now.return_value
        clock.nanoseconds = T - 50 * MS

        def status():
            return self.api.handle('GET', '/api/vision', Message(), BytesIO(), self.cache)

        def fresh_feedback(timeout):
            clock.nanoseconds = T + 50 * MS
            for key in pose_capture.ARM:
                for msg in messages[key].values():
                    capture.receive(key, msg)

        with patch.object(pose_capture, 'CONFIG', path):
            site = pose_capture._reference(pose_capture.load_site(self.cache))
            capture = self.cache.pose_capture = pose_capture.Capture(node, self.cache, site, None, None)
            capture.receive('tool', arm(clock.nanoseconds, .4))
            capture.receive('offset', arm(clock.nanoseconds, .01, frame='Arm_Tip'))
            before = status()
            self.assertFalse(before['wrist']['ready'])
            self.assertTrue(before['wrist']['taught']['ready'])
            request = dict(action='record', revision=before['wrist']['taught']['revision'])
            with patch.object(capture.cv, 'wait', side_effect=fresh_feedback):
                result = self.teach(request)
            self.assertEqual(result, status())
            self.assertEqual(result['handeye'], before['handeye'])
            self.assertEqual(result['wrist']['factory'], 'pending')
            self.assertEqual(result['wrist']['taught']['source'], 'recorded')
            self.assertNotEqual(result['wrist']['taught']['revision'], request['revision'])
            with self.assertRaises(vision.VisionError) as error:
                self.teach(request)
            self.assertEqual(error.exception.status, 409)
            saved = pose_capture._reference(pose_capture._read_site(path))
            self.assertEqual(saved, capture.cfg)
            self.assertEqual(saved, dict(cfg, R_taught=saved['R_taught'], taught_source='recorded'))
            np.testing.assert_allclose(saved['R_taught'], [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-12)
            self.api.session.exchange.assert_not_called()

    def test_teach_requires_versioned_request_and_forbids_client_supplied_pose_or_path(self):
        valid = dict(action='record', revision='a' * 64)
        for bad in [dict(action='record'), dict(valid, action='apply'), dict(valid, revision='old'),
                    dict(valid, revision=None), dict(valid, R_taught=np.eye(3).tolist()),
                    dict(valid, path='other.json')]:
            with self.subTest(data=bad), self.assertRaises(vision.VisionError) as error:
                self.teach(bad)
            self.assertEqual(error.exception.status, 400)
        for options in (dict(mime='text/plain'), dict(extra=1), dict(extra=256)):
            with self.subTest(options=options), self.assertRaises(vision.VisionError) as error:
                self.teach(valid, **options)
            self.assertEqual(error.exception.status, 400)
        self.cache.pose_capture.record.assert_not_called()

    def test_teach_requires_site_and_active_rebarpose_and_excludes_concurrent_inference(self):
        request = dict(action='record', revision='a' * 64)
        capture = self.cache.pose_capture
        for guard in (patch.object(self.cache, 'pose_capture', None),
                      patch.object(self.api, 'active', 'other'), self.api.lock):
            with guard, self.assertRaises(vision.VisionError) as error:
                self.teach(request)
            self.assertEqual(error.exception.status, 409)
        capture.record.assert_not_called()
        self.api.session.exchange.assert_not_called()

    def test_wrist_status_preserves_handeye_preview_and_never_starts_inference(self):
        cache = Telemetry(pose_capture.IMAGE['color'], 'base')
        cfg = dict(sample()[0], verified=False)

        def status():
            return self.api.handle('GET', '/api/vision', Message(), BytesIO(), cache)

        with TemporaryDirectory() as tmp, patch.object(pose_capture, 'CONFIG', Path(tmp) / 'site.json'):
            pose_capture.load_site(cache)
            self.assertNotIn('handeye', status())
            self.assertIn('缺少现场标定', status()['wrist']['reason'])
            pose_capture.CONFIG.write_text(json.dumps(cfg))
            pose_capture.load_site(cache)
            data = status()
            self.assertFalse(data['wrist']['ready'])
            self.assertIn('待核验', data['wrist']['reason'])
            self.assertEqual(data['handeye']['matrix'], cfg['T_G_C'])
            self.assertNotIn(cfg['camera']['serial'], json.dumps(data))
            cache.pose_capture = Mock()
            cache.pose_capture.issues.return_value = ['等待机械臂']
            self.assertTrue(status()['handeye']['ready'])
            self.assertFalse(status()['wrist']['ready'])
            cache.pose_capture.issues.return_value = []
            self.assertTrue(status()['wrist']['ready'])
            cache.pose_capture.capture.assert_not_called()
            self.api.session.exchange.assert_not_called()

    def test_live_capture_reaches_worker_and_preserves_correct_time(self):
        def exchange(packet, item, source):
            self.assertEqual(source, 'ros6')
            *_, geo, _, rgb = worker._scene(self.pipeline, source, packet)
            self.assertEqual(rgb, self.parts['rgb.png'])
            self.assertEqual(geo['capture_state']['stamp_ns'], T)
            self.assertEqual((geo['frame'], geo['tool']), ('Base', 'Abc'))
            np.testing.assert_allclose(np.asarray(geo['T_B_C'])[:3, 3], [.4, .08, .25])
            return dict(mode='stereo', frame='Base', tool='Abc', depth_png='png',
                        depth_image='preview', detections=[])
        self.api.session.exchange.side_effect = exchange
        result = self.post()
        self.assertEqual((result['stamp_ns'], result['source']), (str(T), 'ros6'))
        self.assertTrue(result['offline_only'])
        self.assertFalse(result['physical_accuracy_verified'])
        self.cache.capture_pose_scene.assert_called_once()
        self.pipeline.inputs.assert_called_once()

    def test_browser_cannot_submit_a_live_capture_or_override_geometry(self):
        packet, _ = vision._pose_frame(self.cache)
        self.cache.reset_mock()
        with self.assertRaises(vision.VisionError) as error:
            self.post(packet)
        self.assertEqual(error.exception.status, 400)
        self.cache.capture_pose_scene.assert_not_called()
        self.api.session.exchange.assert_not_called()

    def test_never_fall_back_to_rgb_on_failed_capture(self):
        self.cache.capture_pose_scene.side_effect = ValueError('无同步数据')
        with self.assertRaisesRegex(vision.VisionError, '无同步数据') as error:
            self.post()
        self.assertEqual(error.exception.status, 503)
        self.cache.frame_sample.assert_not_called()
        self.api.session.exchange.assert_not_called()

    def test_worker_rejects_stale_arm_bracket_or_wrong_tool(self):
        original = self.parts['geometry.json']
        for bad in ('tool', 'time'):
            geo = json.loads(original)
            if bad == 'time':
                geo['capture_state']['arm_after_ns'] = T - 1
            else:
                geo['tool'] = 'Arm_Tip'
            self.parts['geometry.json'] = json.dumps(geo).encode()
            packet, _ = vision._pose_frame(self.cache)
            with self.assertRaises(ValueError):
                worker._scene(self.pipeline, 'ros6', packet)
        self.pipeline.inputs.assert_not_called()

    def test_worker_missing_depth_is_not_a_valid_live_result(self):
        self.api.session.exchange.return_value = dict(mode='rgb', detections=[])
        with self.assertRaisesRegex(vision.VisionError, '未返回完整'):
            self.post()
        self.assertEqual(self.api.seq, 0)
