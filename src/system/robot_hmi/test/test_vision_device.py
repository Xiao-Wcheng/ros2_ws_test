"""No physical device is required for catalog and worker routing tests."""
from io import BytesIO
from pathlib import Path
import json
import os
import sys
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import vision


class DeviceTest(TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        env = patch.dict(os.environ, G_ROBOT_MODELS=str(self.root), G_ROBOT_REBARPOSE='',
                         G_ROBOT_VISION_PYTHON='')
        env.start()
        self.addCleanup(env.stop)
        self.gpu = self.root / 'gpu'
        self.gpu.touch()
        gpu = patch.object(vision, 'GPU_PYTHON', self.gpu)
        gpu.start()
        self.addCleanup(gpu.stop)

    def test_catalog_device_is_limited_to_current_session(self):
        v = vision.Vision()
        v.models = {'a': dict(id='a', device='cpu', fallback_reason='prior failure'),
                    'b': dict(id='b', device='cuda')}
        v.active = 'a'
        self.assertEqual([m['device'] for m in v.view()['models']], ['auto', 'auto'])
        v.session = Mock(info=dict(device='cuda'), providers=['cpu', 'cuda'])
        v.session.proc.poll.return_value = None
        view = v.view()['models']
        self.assertEqual([m['device'] for m in view], ['cuda', 'auto'])
        self.assertNotIn('fallback_reason', view[0])
        v.session.info = dict(device='cpu', fallback_reason='CUDA unavailable')
        self.assertEqual(v.view()['models'][0]['fallback_reason'], 'CUDA unavailable')
        v.session.proc.poll.return_value = 1
        self.assertEqual(v.view()['models'][0]['device'], 'auto')
        self.assertEqual(v.view()['providers'], [])

    def test_frame_device_overrides_metadata(self):
        v = vision.Vision()
        v.active = v.builtin = 'a'
        v.pipeline = Mock(info=dict(kind='rebarpose', device='auto'))
        v.session = Mock()
        v.session.proc.poll.return_value = None
        v.session.exchange.return_value = dict(device='cuda', detections=[])
        self.assertEqual(v.detect('a', 'file', b'x', None)['device'], 'cuda')

    def test_new_gpu_worker_and_cpu_backup(self):
        pipeline = Mock(python=self.root / 'cpu')
        def process(*messages):
            p = Mock(stdin=BytesIO(), stdout=BytesIO(b''.join(
                json.dumps(m).encode()+b'\n' for m in messages)))
            p.poll.return_value = 0
            return p
        with patch.object(vision.subprocess, 'Popen', side_effect=[
            process(dict(status=503, error='init failed')),
            process(dict(info={}, providers=['cpu']), dict(device='cpu', detections=[]))
        ]) as popen:
            worker = vision.Session(self.root, pipeline)
            self.addCleanup(worker.close)
            pipeline.verify.assert_called_once()
            self.assertEqual([c.args[0][0] for c in popen.call_args_list],
                             [str(self.gpu), str(pipeline.python)])
            reply = worker.exchange(b'frame', dict(kind='rebarpose'), 'file')
            self.assertIn('GPU', reply['fallback_reason'])
            self.assertEqual(worker.info['device'], 'cpu')

    def test_model_rejection_does_not_try_another_worker(self):
        with patch.object(vision.Session, '_start', side_effect=vision.VisionError('invalid')) as start:
            with self.assertRaises(vision.VisionError):
                vision.Session(self.root)
            start.assert_called_once()
