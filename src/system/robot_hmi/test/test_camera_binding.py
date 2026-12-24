"""Offline checks for resolving a previously calibrated wrist camera at connection time."""
from copy import deepcopy
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import camera_binding as binding
import pose_capture as pc
from test_pose_capture import sample


class CameraBindingTest(unittest.TestCase):
    def setUp(self):
        self.cfg, self.frames = sample()
        self.cfg.update(camera_binding='match_factory', reference_confirmed=True, verified=False)
        camera = self.cfg['camera']
        camera['serial'] = camera['rgb']['serial'] = None
        # Custom OpenCV calibration is deliberately distinct from the sensor's RGB model.
        camera['rgb'].update(K=[[890., 0, 639.], [0, 891., 358.], [0, 0, 1]],
                             coeffs=[.1, -.2, 0., 0., .1])
        meta = self.cfg['source_metadata']
        self.actual = dict(
            serial='001234567890',
            factory_rgb=deepcopy(camera['factory_rgb']),
            depth=deepcopy(camera['depth']),
            depth_scale_m=camera['depth_scale_m'],
            left=deepcopy(meta['left_ir_intrinsics']),
            right=deepcopy(meta['left_ir_intrinsics']),
            depth_to_color=dict(rotation_column_major=list(camera['depth_to_color_rotation_column_major']),
                                translation_m=list(camera['depth_to_color_translation_m'])),
            depth_to_ir_left=deepcopy(meta['depth_to_ir_left']),
            left_to_right=dict(rotation_column_major=[1, 0, 0, 0, 1, 0, 0, 0, 1],
                               translation_m=[-.05, 0., 0.]),
        )

    def test_live_geometry_uses_current_factory_data_and_preserves_custom_rgb(self):
        self.actual['factory_rgb']['K'][0][0] += .003
        self.actual['left_to_right']['translation_m'][0] = -.050003
        cfg, actual = deepcopy(self.cfg), deepcopy(self.actual)
        overlay = binding.match(self.cfg, self.actual)
        self.assertEqual(set(overlay), {'camera', 'stereo', 'source_metadata'})
        self.assertEqual(overlay['camera']['factory_rgb'], actual['factory_rgb'])
        self.assertEqual(overlay['camera']['rgb'], dict(cfg['camera']['rgb'], serial=actual['serial']))
        self.assertEqual(overlay['camera']['serial'], actual['serial'])
        self.assertEqual(overlay['stereo']['baseline_m'], .050003)
        live = pc._validate_parameters(dict(self.cfg, **overlay))
        frame = pc.synchronize(self.frames)
        for key in pc.IMAGE:
            pc._check_camera(live, key, frame[key], frame[key+'_info'])
        geo = pc.geometry(live, frame)
        self.assertEqual(geo['camera']['rgb'], live['camera']['rgb'])
        self.assertEqual(geo['R_taught'], cfg['R_taught'])
        self.assertEqual((geo['frame'], geo['tool']), ('Base', 'Abc'))
        self.assertFalse(geo['physical_accuracy_verified'])
        self.assertEqual(self.cfg, cfg)
        self.assertEqual(self.actual, actual)

    def test_matching_requires_confirmed_custom_reference_without_fabricated_serial(self):
        self.assertTrue(binding.automatic(self.cfg))
        self.assertFalse(binding.automatic({}))
        self.assertEqual(pc._reference(self.cfg), self.cfg)
        for change in [dict(reference_confirmed=False), dict(camera_binding='fixed')]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                pc._reference(dict(self.cfg, **change))
        self.cfg['camera']['intrinsics_source'] = 'factory'
        with self.assertRaisesRegex(ValueError, 'RGB'):
            pc._reference(self.cfg)

    def test_invalid_or_mismatched_serial_cannot_be_substituted(self):
        for value in ['DEMO-ONLY', '123', '', 123456789, None]:
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, '序列号'):
                binding.match(self.cfg, dict(self.actual, serial=value))
        for item in [self.cfg['camera'], self.cfg['camera']['rgb']]:
            with patch.dict(item, serial='999999999999'), self.assertRaisesRegex(ValueError, '序列号'):
                binding.match(self.cfg, self.actual)

    def test_signed_baseline_and_every_factory_stream_must_match(self):
        cfg = deepcopy(self.cfg)
        for key, updates in [
            ('left_to_right', dict(translation_m=[.05, 0, 0])),
            ('left_to_right', dict(translation_m=[-.051, 0, 0])),
            ('left_to_right', dict(translation_m=[-.05, .01, 0])),
            ('left_to_right', dict(rotation_column_major=[1, 0, 0, 0, 1, 0, 0, 0, -1])),
            ('depth_to_color', dict(translation_m=[0, 0, 0])),
            ('depth_to_ir_left', dict(translation_m=[.001, 0, 0])),
            ('factory_rgb', dict(fps=15)),
            ('factory_rgb', dict(K=cfg['camera']['rgb']['K'])),
            ('depth', dict(coeffs=[0, 0, float('nan'), 0, 0])),
            ('left', dict(width=1280)),
            ('right', dict(distortion_model='none')),
        ]:
            actual = deepcopy(self.actual)
            actual[key].update(updates)
            with self.subTest(stream=key, updates=updates), self.assertRaises(ValueError):
                binding.match(self.cfg, actual)
        with self.assertRaisesRegex(ValueError, '深度单位'):
            binding.match(self.cfg, dict(self.actual, depth_scale_m=.002))
        self.assertEqual(self.cfg, cfg)

    @patch('camera_binding.read_factory')
    def test_session_cannot_reuse_previous_binding_on_disconnect(self, read):
        capture = pc.Capture(Mock(), Mock(), self.cfg, Mock(), Mock())
        with self.assertRaises(ValueError):
            capture.live_config()
        read.return_value = self.actual
        overlay = capture.probe_camera()
        read.assert_called_once_with(None)
        with self.assertRaises(ValueError):
            capture.live_config()
        capture.bind_camera(overlay)
        self.assertEqual(capture.live_config()['camera']['serial'], self.actual['serial'])
        capture.latest.update({k: 1 for k in pc.TOPICS})
        capture.bind_camera(None)
        self.assertEqual(set(capture.latest), set(pc.ARM))
        with self.assertRaises(ValueError):
            capture.live_config()
        self.assertIsNone(self.cfg['camera']['serial'])
        read.return_value = dict(self.actual, depth_scale_m=.01)
        with self.assertRaisesRegex(ValueError, '深度单位'):
            capture.probe_camera()
        with self.assertRaisesRegex(ValueError, '深度单位'):
            capture.live_config()

    @patch('camera_binding.read_factory')
    def test_pinned_camera_and_probe_failures(self, read):
        cam = self.cfg['camera']
        cam['serial'] = cam['rgb']['serial'] = self.actual['serial']
        read.return_value = self.actual
        binding.probe(self.cfg)
        read.assert_called_once_with(self.actual['serial'])
        for failure in [subprocess.TimeoutExpired('probe', 5), OSError(), {}, None]:
            read.side_effect = [failure]
            with self.subTest(failure=failure), self.assertRaisesRegex(ValueError, 'D435i'):
                binding.probe(self.cfg)
