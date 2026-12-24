"""RebarPose adapter regressions with synthetic images and a fake inference package."""
import base64
import hashlib
from io import BytesIO
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from robot_vision import rebarpose_worker as worker


def frame(size=(1280, 720), fmt='PNG', orientation=1, mode='RGB', color=0):
    buf = BytesIO()
    exif = Image.Exif()
    exif[274] = orientation
    Image.new(mode, size, color=color).save(buf, fmt, exif=exif)
    return buf.getvalue()


def point(cls=0):
    return dict(class_id=cls, confidence=.91, bbox=[200, 100, 280, 180],
                joint_center=dict(u=242.5, v=135.25))


class RebarPoseTest(unittest.TestCase):
    def setUp(self):
        self.api = Mock()
        self.api.detect.return_value = ([point(), point(1)], {})

    def test_rgb_uses_joint_not_box_center_and_never_returns_poses(self):
        raw = frame(fmt='JPEG')
        data = worker.infer(self.api, 'ros', raw)
        self.assertEqual(data['mode'], 'rgb')
        self.assertEqual(data['timings_ms']['stereo'], 0)
        self.assertEqual(data['timings_ms']['geometry'], 0)
        self.assertGreaterEqual(data['timings_ms']['detect'], 0)
        self.assertNotIn('available', data)
        self.assertEqual(base64.b64decode(data['image'].split(',')[1]), raw)
        first, second = data['detections']
        self.assertEqual(first, dict(class_id=0, point_id=0, score=.91,
                                     center=[242.5, 135.25], box=[200, 100, 280, 180]))
        self.assertEqual(second['class_id'], 1)
        self.api.disparity.assert_not_called()
        self.api.compute.assert_not_called()

    def test_native_required_except_simulation(self):
        small = frame((640, 360), mode='RGBA')
        for source in ('file', 'ros'):
            with self.assertRaisesRegex(ValueError, '1280'):
                worker.infer(self.api, source, small)
        self.api.detect.assert_not_called()
        data = worker.infer(self.api, 'sim', small)
        image, = self.api.detect.call_args.args
        self.assertEqual(image.shape, (720, 1280, 3))
        self.assertEqual((data['width'], data['height']), (640, 360))
        self.assertTrue(data['sim_resized'])
        self.assertEqual(data['detections'][0]['center'], [121.25, 67.625])
        self.assertEqual(data['detections'][0]['box'], [100, 50, 140, 90])
        self.api.compute.assert_not_called()

    def test_exif_rotation_matches_returned_image(self):
        data = worker.infer(self.api, 'file', frame((720, 1280), 'JPEG', 6))
        with Image.open(BytesIO(base64.b64decode(data['image'].split(',')[1]))) as im:
            self.assertEqual(im.size, (1280, 720))
            self.assertEqual(im.getexif().get(274, 1), 1)
        self.assertEqual(self.api.detect.call_args.args[0].shape, (720, 1280, 3))

    def test_reject_invalid_source_and_sample_override(self):
        for source, raw in [('sample', b'bad'), ('../../sample', b''), ('ros', b'bad'),
                            ('file', frame(mode='L')), ('sim', frame((320, 180)))]:
            with self.subTest(source=source), self.assertRaises(ValueError):
                worker.infer(self.api, source, raw)
        self.api.inputs.assert_not_called()
        self.api.detect.assert_not_called()

    def test_pipe_isolates_stdout_and_recovers_after_invalid_photo(self):
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / 'inference.py').write_text(
                'from types import SimpleNamespace\n'
                'ort = SimpleNamespace(get_available_providers=lambda: ["CPUExecutionProvider"])\n'
                'loaded = []\n'
                'def load(name): loaded.append(name)\n')
            (Path(tmp) / 'run.py').write_text(
                "from contextlib import nullcontext as offline_guard\n"
                "from inference import loaded\n"
                "print('library message')\n"
                "def detect(rgb):\n"
                "    assert loaded == ['two_class', 'single_class', 'local_conv', 'foundationstereo']\n"
                "    return [], {}\n")
            def request(image):
                return json.dumps(dict(size=len(image), source='ros')).encode() + b'\n' + image
            proc = subprocess.run([sys.executable, '-I', '-B', worker.__file__, tmp],
                                  input=b'{"action":"prepare"}\n' + request(b'bad') + request(frame(fmt='JPEG')),
                                  capture_output=True, timeout=20, check=True)
            hello, ready, error, result = map(json.loads, proc.stdout.splitlines())
            self.assertEqual(hello, dict(info={}, providers=['cpu']))
            self.assertGreaterEqual(ready.pop('elapsed_ms'), 0.)
            self.assertEqual(ready, dict(action='prepare', device='cpu'))
            self.assertIn('error', error)
            self.assertEqual(result['device'], 'cpu')
            self.assertEqual(result['detections'], [])
            self.assertIn(b'library message', proc.stderr)


class StereoTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        (self.root / 'models').mkdir()
        (self.root / 'models/foundationstereo.onnx').touch()
        self.raw = {'rgb.png': frame(), 'left_ir.png': frame((640, 480), mode='L'),
                    'right_ir.png': frame((640, 480), mode='L', color=2)}
        self.geo = dict(camera=dict(serial='synthetic', rgb=dict(width=1280, height=720),
                                    depth=dict(width=640, height=480)),
                        T_B_C=np.eye(4).tolist(), R_taught=np.eye(3).tolist(),
                        capture_state=dict(R_B_G=np.eye(3).tolist()),
                        depth_settings=dict(min_depth_m=.2, max_depth_m=1.5))
        self.api = Mock(HERE=self.root)
        self.api.DepthSettings.side_effect = SimpleNamespace
        self.api.inputs.side_effect = self.inputs
        self._guard({name: '1'*64 for name in [*worker.SCENE_LIMITS, 'T_B_C']})
        self.z = np.zeros((720, 1280), np.float32)
        self.z[0, :5] = [.65432, float('nan'), 0., -1., 80.]
        self.api.detect.return_value = ([point(), point(1), point()], {})
        self.api.disparity.return_value = 'disp'
        self.api.geometry.return_value = 'cloud', self.z
        self.api.compute.side_effect = self.compute

    def _guard(self, row):
        # Synthetic reference digests exercise the second-record branch.
        records = [{name: '0'*64 for name in row}, row]
        (self.root / 'scene_guards.json').write_text(json.dumps(records))

    def inputs(self, folder):
        self.assertEqual({p.name for p in folder.iterdir()}, set(worker.SCENE_LIMITS))
        g = json.loads((folder / 'geometry.json').read_bytes())
        return 'rgb', 'left', 'right', g, {}, False

    def payload(self):
        data = dict(self.raw, **{'geometry.json': json.dumps(self.geo).encode()})
        return json.dumps({k: base64.b64encode(v).decode() for k, v in data.items()}).encode()

    def compute(self, items, cloud, z, geo):
        self.assertIs(z, self.z)
        self.assertAlmostEqual(float(z[0, 0]), .65432, places=6)
        for i, status in enumerate(['REJECTED', 'TIED', 'AVAILABLE']):
            items[i].update(id=i, decision=status, reasons=['depth'] if i == 0 else [])
        return {2: dict(id=2, base_tcp_m=[.5, -.62, .125], rpy_deg=[0, 0, 90],
                        R_B_G=[[0, -1, 0], [1, 0, 0], [0, 0, 1]], camera_xyz_m=[.1, .2, .65432],
                        valid_depth_samples=9)}

    def test_sim6_converts_opaque_canvases_and_uses_original_depth_and_pose(self):
        self.geo.update(tool='G', frame='Base')
        self.geo['camera']['serial'] = 'STUDIO-SIM'
        self.raw['rgb.png'] = frame(mode='RGBA', color=(7, 9, 12, 255))
        self.raw['left_ir.png'] = frame((640, 480), color=(34, 34, 34))
        self.raw['right_ir.png'] = frame((640, 480), color=(45, 45, 45))
        with self.assertRaises(ValueError):
            worker._decode_scene(self.payload())  # Strict original capture validation.
        files = worker._decode_scene(self.payload(), simulation=True)
        for k, mode in [('left_ir.png', 'L'), ('right_ir.png', 'L'), ('rgb.png', 'RGB')]:
            with Image.open(BytesIO(files[k])) as im:
                self.assertEqual(im.mode, mode)
        d = worker.infer(self.api, 'sim6', self.payload())
        self.api.disparity.assert_called_once_with('left', 'right')
        self.api.geometry.assert_called_once_with('rgb', 'disp', self.geo, {})
        self.assertEqual(d['detections'][2]['base_tcp_mm'], [500, -620, 125])
        self.assertEqual(d['mode'], 'stereo')
        self.assertIsNone(d['detections'][0]['base_tcp_mm'])
        self.assertIsNone(d['detections'][1]['base_tcp_mm'])

    def test_sim6_missing_ir_or_invalid_capture_never_falls_back_to_rgb(self):
        with self.assertRaises(ValueError):
            worker.infer(self.api, 'sim6', self.payload())
        self.geo.update(tool='G')
        self.geo['camera']['serial'] = 'STUDIO-SIM'
        self.raw.pop('right_ir.png')
        with self.assertRaises(ValueError):
            worker.infer(self.api, 'sim6', self.payload())
        self.api.compute.assert_not_called()
        self.api.detect.assert_not_called()

    def test_verified_scene_poses_depth_preview_and_metric_png(self):
        with patch.object(worker, 'time') as clock:
            clock.monotonic.side_effect = [0, 1, 1.013, 1.058, 1.112, 1.114, 1.118]
            data = worker.infer(self.api, 'scene', self.payload())
        self.assertEqual(data['timings_ms'], {'detect': 13., 'stereo': 45., 'geometry': 54.})
        self.assertEqual(data['elapsed_ms'], 1118.)
        self.assertFalse(self.api.inputs.call_args.args[0].exists())
        self.api.disparity.assert_called_once_with('left', 'right')
        self.api.geometry.assert_called_once_with('rgb', 'disp', self.geo, {})
        self.assertEqual((data['mode'], data['available'], data['rejected']), ('stereo', 1, 1))
        self.assertEqual((data['frame'], data['tool']), ('Base', 'G'))
        self.assertFalse(data['physical_accuracy_verified'])
        first, second, third = data['detections']
        self.assertEqual(first['reasons'], ['depth'])
        for point_data in [first, second]:
            for key in ('base_tcp_mm', 'camera_xyz_mm', 'rpy_deg', 'rpy_rad', 'R_B_G'):
                self.assertIsNone(point_data[key])
        self.assertEqual(third['point_id'], 2)
        self.assertEqual(third['base_tcp_mm'], [500, -620, 125])
        np.testing.assert_allclose(third['camera_xyz_mm'], [100, 200, 654.32])
        np.testing.assert_allclose(third['rpy_rad'], [0, 0, np.pi/2])
        self.assertEqual(third['rpy_deg'], [0, 0, 90])
        self.assertEqual(third['valid_depth_samples'], 9)
        self.assertEqual(third['R_B_G'][1], [1, 0, 0])
        self.assertEqual(data['depth_range_mm'], [200, 1500])
        with Image.open(BytesIO(base64.b64decode(data['depth_png'].split(',')[1]))) as depth:
            self.assertEqual(depth.size, (1280, 720))
            self.assertEqual(list(np.array(depth)[0, :5]), [654, 0, 0, 0, 0])
        with Image.open(BytesIO(base64.b64decode(data['depth_image'].split(',')[1]))) as image:
            self.assertEqual(image.size, (1280, 720))
            self.assertNotEqual(image.getpixel((0, 0)), (0, 0, 0))
            self.assertEqual(image.getpixel((1, 0)), (0, 0, 0))

    def test_depth_without_registered_support_fails(self):
        self.z.fill(0)
        with self.assertRaisesRegex(ValueError, '深度'):
            worker.infer(self.api, 'scene', self.payload())

    def test_ros6_needs_abc_and_synchronized_pose_bracket(self):
        with self.assertRaisesRegex(ValueError, 'Abc'):
            worker.infer(self.api, 'ros6', self.payload())
        self.geo.update(frame='Base', tool='Abc')
        now = 1700000000000000007
        state = self.geo['capture_state']
        state.update(dict.fromkeys(worker.STAMP_KEYS, now))
        state.update(arm_before_ns=now-10000000, arm_after_ns=now+10000000)
        for wrong in [now+13000000, now-11000000, None, str(now)]:
            state['left_stamp_ns'] = wrong
            with self.assertRaisesRegex(ValueError, '采集时间'):
                worker.infer(self.api, 'ros6', self.payload())
        self.api.detect.assert_not_called()
        state['left_stamp_ns'] = now+100
        data = worker.infer(self.api, 'ros6', self.payload())
        self.assertEqual(data['tool'], 'Abc')
        self.assertEqual(data['capture_stamps_ns']['color_stamp_ns'], str(now))

    def test_no_mixed_reference_geometry_or_images(self):
        raw = worker._decode_scene(self.payload())
        guard = {k: hashlib.sha256(v).hexdigest() for k, v in raw.items()}
        guard['T_B_C'] = worker._transform_digest(self.geo['T_B_C'])
        self._guard(guard)
        worker.infer(self.api, 'scene', self.payload())
        self.raw['rgb.png'] = frame(color=1)
        with self.assertRaisesRegex(ValueError, '不可拆分'):
            worker.infer(self.api, 'scene', self.payload())
        self.geo['label'] = 'same_transform'
        self._guard({**{name: '1'*64 for name in raw}, 'T_B_C':guard['T_B_C']})
        with self.assertRaisesRegex(ValueError, '不可拆分'):
            worker.infer(self.api, 'scene', self.payload())
        self.assertEqual(self.api.inputs.call_count, 1)

    def test_strict_file_set_and_geometry(self):
        data = json.loads(self.payload())
        for bad in [b'{}', b'{"rgb.png":1,"rgb.png":2}', b'not json',
                    json.dumps({**data, '../other': 'x'}).encode(),
                    json.dumps({**data, 'left_ir.png': data['rgb.png']}).encode(),
                    json.dumps({**data, 'geometry.json': '###'}).encode()]:
            with self.assertRaises(ValueError):
                worker.infer(self.api, 'scene', bad)
        for malformed in [np.eye(3).tolist(), [[float('inf')]*4]*4, None]:
            self.geo['T_B_C'] = malformed
            with self.assertRaises(ValueError):
                worker.infer(self.api, 'scene', self.payload())
        self.api.detect.assert_not_called()

    def test_missing_stereo_package_never_falls_back_to_rgb(self):
        (self.root / 'models/foundationstereo.onnx').unlink()
        with self.assertRaisesRegex(ValueError, '四模型'):
            worker.infer(self.api, 'scene', self.payload())
        self.api.detect.assert_not_called()


class SessionsTest(unittest.TestCase):
    def setUp(self):
        self.module, self.runtime = Mock(), Mock()
        self.module.MODEL_DIR = Path('/models')
        self.module.EXPECTED = {'two_class.onnx': 'trusted'}
        self.module.digest.return_value = 'trusted'
        self.module.ort.get_available_providers.return_value = ['CUDAExecutionProvider', 'CPUExecutionProvider']
        self.runtime.prepare_cuda.return_value = True
        self.gpu = self.module.ort.InferenceSession.return_value
        self.gpu.get_providers.return_value = ['CUDAExecutionProvider', 'CPUExecutionProvider']
        self.sessions = worker.ModelSessions(self.module, self.runtime)

    def component(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        raw = b'synthetic replacement'
        sha = hashlib.sha256(raw).hexdigest()
        path = Path(tmp.name).resolve() / (sha + '.onnx')
        path.write_bytes(raw)
        return {'path': str(path), 'sha256': sha}

    def test_component_config_rejects_unknown_role_untrusted_paths_and_duplicate_fields(self):
        item = self.component()
        path = Path(item['path'])
        self.assertEqual(worker._components('{}'), {})
        for config in [{'other': item}, {'local_conv': dict(item, sha256='bad')},
                       {'local_conv': dict(item, path=path.name)},
                       {'local_conv': dict(item, sha256='a'*64)},
                       {'two_class': dict(item, extra=True)}, {'single_class': None}]:
            with self.subTest(config=config), self.assertRaises(ValueError):
                worker._components(json.dumps(config))
        with self.assertRaises(ValueError):
            worker._components('{"two_class":{},"two_class":{}}')
        target = path.rename(path.with_name('renamed'))
        path.symlink_to(target)
        with self.assertRaises(ValueError):
            worker._components(json.dumps({'two_class': item}))

    @patch('robot_vision.rebarpose_worker.traceback.print_exc')
    def test_cuda_retry_keeps_the_same_custom_detector_and_other_cpu_models(self, _):
        item = self.component()
        overrides = worker._components(json.dumps({'two_class': item}))
        self.module.digest.side_effect = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
        sessions = worker.ModelSessions(self.module, self.runtime, overrides)
        cpu = Mock()
        self.module.ort.InferenceSession.side_effect = [self.gpu, cpu]
        self.gpu.run.side_effect = RuntimeError('CUDA failure')
        with patch.object(worker, 'infer') as infer:
            def forward(*args):
                sessions.load('two_class').run(None, {})
                return {}
            infer.side_effect = forward
            result = sessions.process(self.module, 'sim', b'test')
        self.assertEqual(result['device'], 'cpu')
        self.assertGreaterEqual(result['timings_ms']['retry_ms'], 0)
        first, second = self.module.ort.InferenceSession.call_args_list
        self.assertEqual(first.args, (item['path'],))
        self.assertEqual(second.args, first.args)
        self.assertEqual(second.kwargs['providers'], ['CPUExecutionProvider'])
        self.assertIs(sessions.load('two_class'), cpu)
        cpu.run.assert_called_once()
        sessions.load('local_conv')
        self.module.load.assert_called_once_with('local_conv')

    def test_changed_local_files_block_both_devices_without_builtin_substitution(self):
        item = self.component()
        overrides = worker._components(json.dumps({'single_class': item}))
        Path(item['path']).write_bytes(b'unexpected')
        self.module.digest.side_effect = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
        for use_cuda in [True, False]:
            self.runtime.prepare_cuda.return_value = use_cuda
            sessions = worker.ModelSessions(self.module, self.runtime, overrides)
            with self.assertRaisesRegex(ValueError, '校验失败'):
                sessions.load('single_class')
        self.module.ort.InferenceSession.assert_not_called()
        self.module.load.assert_not_called()

    def test_worker_depth_provenance_uses_the_selected_stereo_hash(self):
        item = self.component()
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / 'inference.py').write_text(
                'from types import SimpleNamespace\n'
                'ort = SimpleNamespace(get_available_providers=lambda: ["CPUExecutionProvider"])\n'
                'MODEL_SHA = "builtin"\n'
                'def load(name): raise AssertionError(name)\n')
            (Path(tmp) / 'run.py').write_text(
                'from contextlib import nullcontext as offline_guard\n'
                'from inference import MODEL_SHA\n'
                'def detect(rgb):\n'
                f'    assert MODEL_SHA == {item["sha256"]!r}\n'
                '    return [], {}\n')
            image = frame()
            request = json.dumps(dict(size=len(image), source='file')).encode() + b'\n' + image
            env = dict(os.environ, G_ROBOT_COMPONENTS=json.dumps({'foundationstereo': item}))
            proc = subprocess.run([sys.executable, '-I', '-B', worker.__file__, tmp],
                                  input=request, env=env, capture_output=True, timeout=20, check=True)
            _, result = map(json.loads, proc.stdout.splitlines())
            self.assertEqual(result['detections'], [])

    def test_warm_inference_reuses_verified_session(self):
        first = self.sessions.load('two_class')
        self.assertIs(first, self.sessions.load('two_class'))
        self.module.ort.InferenceSession.assert_called_once()
        self.module.digest.assert_called_once()
        self.gpu.disable_fallback.assert_called_once()
        self.module.load.assert_not_called()

    def test_prepare_opens_all_sessions_once_without_inference(self):
        self.module.EXPECTED = {key + '.onnx': 'trusted' for key in worker.COMPONENTS}
        self.runtime.cuda_provider.return_value = ('CUDAExecutionProvider', {})
        for _ in range(2):
            result = self.sessions.prepare()
            self.assertEqual(result['device'], 'cuda')
            self.assertEqual(result['action'], 'prepare')
            self.assertEqual(set(self.sessions.sessions), set(worker.COMPONENTS))
        self.assertEqual(self.module.ort.InferenceSession.call_count, 4)
        self.gpu.run.assert_not_called()

    @patch('robot_vision.rebarpose_worker.traceback.print_exc')
    def test_prepare_reopens_all_on_cpu_after_cuda_failure(self, _):
        self.module.EXPECTED = {key + '.onnx': 'trusted' for key in worker.COMPONENTS}
        self.module.ort.InferenceSession.side_effect = [self.gpu, RuntimeError('could not load')]
        result = self.sessions.prepare()
        self.assertEqual(result['device'], 'cpu')
        self.assertIn('CUDA', result['fallback_reason'])
        self.assertGreaterEqual(result['timings_ms']['retry_ms'], 0.)
        self.assertEqual([call.args[0] for call in self.module.load.call_args_list], list(worker.COMPONENTS))
        self.assertIs(self.sessions.load('two_class'), self.module.load.return_value)

    def test_stereo_stability_does_not_change_detector_settings(self):
        self.module.EXPECTED['foundationstereo.onnx'] = 'trusted'
        settings = {'use_tf32': '0', 'cudnn_conv_algo_search': 'HEURISTIC'}
        self.runtime.cuda_provider.return_value = ('CUDAExecutionProvider', settings)
        self.sessions.load('foundationstereo')
        args = self.module.ort.InferenceSession.call_args.kwargs
        self.assertIs(args['sess_options'].use_deterministic_compute, True)
        self.assertEqual(args['sess_options'].graph_optimization_level,
                         self.module.ort.GraphOptimizationLevel.ORT_ENABLE_BASIC)
        self.assertEqual(args['providers'][0][1], {'use_tf32': '0', 'cudnn_conv_algo_search': 'DEFAULT'})
        self.assertEqual(settings['cudnn_conv_algo_search'], 'HEURISTIC')

    def test_integrity_error_never_retries(self):
        self.module.digest.return_value = 'wrong'
        with self.assertRaises(ValueError):
            self.sessions.load('two_class')
        self.module.ort.InferenceSession.assert_not_called()
        self.module.load.assert_not_called()

    @patch('robot_vision.rebarpose_worker.traceback.print_exc')
    def test_retry_same_frame_and_remember_cpu(self, _):
        self.gpu.run.side_effect = RuntimeError('CUDA failure')
        with patch.object(worker, 'infer') as infer:
            def forward(pipeline, source, raw):
                self.sessions.load('two_class').run(None, {})
                return {}
            infer.side_effect = forward
            for _ in range(2):
                result = self.sessions.process(self.module, 'sim', b'original')
                self.assertEqual(result['device'], 'cpu')
                self.assertIn('CUDA', result['fallback_reason'])
            self.assertEqual(infer.call_count, 3)
            self.assertEqual(infer.call_args_list[0], infer.call_args_list[1])
            self.module.load.assert_called_once_with('two_class')

    def test_ort_silent_cpu_session_does_not_get_cuda_label(self):
        self.gpu.get_providers.return_value = ['CPUExecutionProvider']
        with self.assertRaises(worker.CudaFailed):
            self.sessions.load('two_class')


if __name__ == '__main__':
    unittest.main()
