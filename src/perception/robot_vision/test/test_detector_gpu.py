"""Provider selection and same-frame fallback without a GPU or driver."""
from io import BytesIO
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from robot_vision.detector import Detector, _session
from robot_vision.worker import infer


CPU = 'CPUExecutionProvider'
CUDA = 'CUDAExecutionProvider'


class ProviderTest(unittest.TestCase):
    def setUp(self):
        self.ort = Mock()
        self.session = self.ort.InferenceSession.return_value
        self.session.get_providers.return_value = [CUDA, CPU]
        self.session.get_inputs.return_value = [Mock(shape=[1, 3, 64, 64])]
        self.session.get_inputs.return_value[0].name = 'images'
        self.pred = [np.array([[[32], [32], [8], [8], [.8]]], dtype=np.float32)]
        self.session.run.return_value = self.pred
        self.session.set_providers.side_effect = self.switch

    def switch(self, providers):
        self.session.get_providers.return_value = providers

    def model(self, device='auto'):
        with patch('robot_vision.detector._open', return_value=(self.session, {'names': ['u']})):
            return Detector('unused.onnx', device)

    @patch('robot_vision.gpu_runtime.prepare_cuda', return_value=True)
    def test_cuda_priority_and_explicit_cpu(self, prepare):
        _, reason = _session(self.ort, b'model', 'auto', True)
        targets = self.ort.InferenceSession.call_args.kwargs['providers']
        self.assertEqual((targets[0][0], targets[1]), (CUDA, CPU))
        self.assertIsNone(reason)
        _session(self.ort, b'model', 'cpu', True)
        self.assertEqual(self.ort.InferenceSession.call_args.kwargs['providers'], [CPU])
        prepare.assert_called_once_with(self.ort)

    @patch('robot_vision.gpu_runtime.prepare_cuda', return_value=False)
    def test_missing_libraries_and_strict_mode(self, prepare):
        _, reason = _session(self.ort, b'model', 'auto', True)
        self.assertIn('CUDA', reason)
        self.assertEqual(self.ort.InferenceSession.call_args.kwargs['providers'], [CPU])
        with self.assertRaisesRegex(ValueError, 'CUDA'):
            _session(self.ort, b'model', 'cuda', True)
        self.ort.InferenceSession.assert_called_once()

    @patch('robot_vision.gpu_runtime.prepare_cuda', return_value=True)
    def test_silent_cpu_fallback_is_reported(self, prepare):
        self.switch([CPU])
        session, reason = _session(self.ort, b'model', 'auto', True)
        self.assertIs(session, self.session)
        self.assertIn('CUDA', reason)
        self.ort.InferenceSession.assert_called_once()
        with self.assertRaisesRegex(ValueError, 'CUDA'):
            _session(self.ort, b'model', 'cuda', True)

    @patch('robot_vision.gpu_runtime.prepare_cuda', return_value=True)
    def test_session_creation_failure_retries_cpu(self, prepare):
        self.switch([CPU])
        self.ort.InferenceSession.side_effect = [RuntimeError('internal detail'), self.session]
        _, reason = _session(self.ort, b'model', 'auto', True)
        self.assertNotIn('internal detail', reason)
        self.assertEqual(self.ort.InferenceSession.call_args.kwargs['providers'], [CPU])

    def test_failed_probe_reports_cpu(self):
        self.session.run.side_effect = [RuntimeError(), self.pred]
        self.assertEqual(self.model().info['device'], 'cpu')
        self.session.set_providers.assert_called_once_with([CPU])

    def test_live_frame_is_retried_once_and_reported_by_worker(self):
        model = self.model()
        self.assertEqual(model.info['device'], 'cuda')
        self.session.run.side_effect = [RuntimeError(), self.pred, self.pred]
        payload = BytesIO()
        Image.new('RGB', (64, 64), 'white').save(payload, format='PNG')
        for _ in range(2):
            result = infer(model, payload.getvalue(), dict(conf=.5, iou=.5))
            self.assertEqual(result['device'], 'cpu')
            self.assertIn('CUDA', result['fallback_reason'])
            self.assertEqual(len(result['detections']), 1)
        self.session.set_providers.assert_called_once_with([CPU])
        self.assertEqual(self.session.run.call_count, 4)  # probe, GPU, CPU, CPU
        calls = self.session.run.call_args_list
        self.assertIs(calls[1].args[1]['images'], calls[2].args[1]['images'])

    def test_strict_gpu_failure_never_retries(self):
        self.session.run.side_effect = RuntimeError('raw CUDA error')
        with self.assertRaisesRegex(ValueError, '^模型推理失败'):
            self.model('cuda')
        self.session.set_providers.assert_not_called()

    def test_double_failure_does_not_loop(self):
        self.session.run.side_effect = RuntimeError('internal detail')
        with self.assertRaisesRegex(ValueError, 'CUDA 与 CPU 推理均失败'):
            self.model()
        self.assertEqual(self.session.run.call_count, 2)
        self.session.set_providers.assert_called_once_with([CPU])
