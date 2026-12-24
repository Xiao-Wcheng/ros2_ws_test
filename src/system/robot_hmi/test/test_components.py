"""Studio RebarPose catalog, using temporary weights and a fake worker."""
from email.message import Message
import hashlib
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import vision
from component_store import SLOTS


class ComponentTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        package = root / 'builtin/package'
        (package / 'models').mkdir(parents=True)
        manifest = ''
        for key in SLOTS:
            path = package / 'models' / (key + '.onnx')
            path.write_bytes(key.encode())
            manifest += hashlib.sha256(path.read_bytes()).hexdigest() + '  models/' + path.name + '\n'
        (package / 'SHA256SUMS').write_text(manifest)
        (package.parent / 'approved.sha256').write_text(hashlib.sha256(manifest.encode()).hexdigest())
        env = patch.dict(os.environ, G_ROBOT_MODELS=str(root / 'models'),
                         G_ROBOT_REBARPOSE=str(package.parent))
        env.start()
        self.addCleanup(env.stop)
        self.v = vision.Vision()
        self.addCleanup(self.v.close)
        self.initial = self.v.view()
        self.rev = self.initial['revision']
        self.v.components.validate = Mock()

    def post(self, url, payload, size=None):
        headers = Message()
        if isinstance(payload, dict):
            payload = json.dumps(payload).encode()
            headers['Content-Type'] = 'application/json'
        else:
            headers['Content-Type'] = 'application/octet-stream'
        headers['Content-Length'] = str(len(payload) if size is None else size)
        return self.v.handle('POST', '/api/vision/' + url, headers, io.BytesIO(payload), None)

    def change(self, key='local_conv', raw=b'local', revision=None, name='v2.onnx', size=None):
        return self.post(f'component?key={key}&name={name}&revision={revision or self.rev}', raw, size)

    def test_persistence_and_independent_reset(self):
        self.assertEqual([row['key'] for row in self.initial['components']], list(SLOTS))
        a = self.change()
        b = self.change('two_class', b'two', a['revision'])
        self.assertEqual(vision.Vision().view(), b)
        self.assertEqual(len(self.v.pipeline.overrides), 2)
        c = self.post('component', dict(action='reset', key='two_class', revision=b['revision']))
        self.assertEqual(c, a)
        self.assertEqual([p.read_bytes() for p in self.v.path.rglob('*.onnx')], [b'local'])
        self.assertEqual(self.v.components.builtin('two_class').read_bytes(), b'two_class')
        self.assertEqual(self.change(raw=b'local_conv', revision=c['revision']), self.initial)

    def test_rejected_input_preserves_worker_and_files(self):
        old = self.change()
        self.v.session = worker = Mock()
        self.v.components.validate.side_effect = vision.VisionError('wrong signature')
        for args in ({'key': 'no'}, {'size': 100}, {'size': 2**31 + 1},
                     {'name': '../model.onnx'}, {'name': 'a.pt'}, {'raw': b'bad'}):
            with self.subTest(args=args), self.assertRaises(vision.VisionError):
                self.change(revision=old['revision'], **args)
        worker.close.assert_not_called()
        self.assertEqual(self.v.components.snapshot['revision'], old['revision'])
        self.assertEqual(len(list(self.v.path.rglob('*.onnx'))), 1)

    def test_failed_commit_does_not_leave_large_file(self):
        real_replace = os.replace

        def fail_index(source, target):
            if target.suffix == '.json':
                raise OSError('full')
            real_replace(source, target)

        with patch('component_store.os.replace', side_effect=fail_index):
            with self.assertRaises(OSError):
                self.change()
        self.assertEqual(self.initial, self.v.view())
        self.assertFalse(list(self.v.path.rglob('*.onnx')))

    def test_stale_requests_cannot_run_or_change_weights(self):
        changed = self.change()
        with self.assertRaises(vision.VisionError) as conflict:
            self.change()
        self.assertEqual(conflict.exception.status, 409)
        for query in ('', '&revision=' + self.rev):
            with self.assertRaises(vision.VisionError) as stale:
                self.post('detect?source=sim6&id=' + self.v.builtin + query, {})
            self.assertEqual(stale.exception.status, 409)
        self.assertEqual(self.v.view(), changed)

    def test_prepare_reuses_worker_and_swap_releases_it(self):
        with patch.object(vision, 'Session') as constructor:
            worker = constructor.return_value
            worker.proc.poll.return_value = None
            worker.info = {}
            worker.prepared = True
            data = dict(action='prepare', id=self.v.builtin, revision=self.rev)
            self.assertTrue(self.post('model', data)['prepared'])
            self.assertTrue(self.post('model', data)['loaded'])
            constructor.assert_called_once()
            worker.exchange.assert_called_with(prepare=True)
            self.assertFalse(self.change()['loaded'])
            worker.close.assert_called_once()
