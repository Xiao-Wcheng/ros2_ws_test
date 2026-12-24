"""Exercise Studio worker lifetime without loading ROS, ONNX or CUDA."""
from concurrent.futures import ThreadPoolExecutor
from email.message import Message
from io import BytesIO
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from threading import Event
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import vision


class WorkerLifetime(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        env = patch.dict(os.environ, G_ROBOT_MODELS=str(self.root / 'models'),
                         G_ROBOT_REBARPOSE=str(self.root / 'builtin'))
        env.start()
        self.addCleanup(env.stop)
        factory = patch.object(vision, 'Session', side_effect=self.worker)
        self.factory = factory.start()
        self.addCleanup(factory.stop)

    @staticmethod
    def worker(*args, **kwargs):
        worker = Mock(info=dict(names=['joint'], device='cuda'), providers=['cpu', 'cuda'])
        worker.closed = Event()
        worker.proc.poll.side_effect = lambda: 0 if worker.closed.is_set() else None
        worker.close.side_effect = worker.closed.set
        worker.exchange.side_effect = lambda *_: dict(device='cuda', detections=[])
        return worker

    def start(self, **settings):
        self.v = vision.Vision(**settings)
        self.addCleanup(self.v.close)

    def get(self):
        return self.v.handle('GET', '/api/vision', Message(), BytesIO(), None)

    def post(self, route, body, mime='application/json'):
        if isinstance(body, dict):
            body = json.dumps(body).encode()
        headers = Message()
        headers['Content-Length'] = str(len(body))
        headers['Content-Type'] = mime
        return self.v.handle('POST', '/api/vision/' + route, headers, BytesIO(body), None)

    def load(self, contents=b'synthetic model'):
        return self.post('import?name=joint.onnx', contents, 'application/octet-stream')['active']

    def detect(self, key):
        return self.post('detect?source=file&id=' + key, b'frame', 'image/png')

    def release(self, key):
        return self.post('model', dict(action='release', id=key))

    def assert_unloaded(self, view, key):
        self.assertIs(view['loaded'], False)
        self.assertEqual(view['active'], key)
        self.assertEqual(view['providers'], [])
        item = next(m for m in view['models'] if m['id'] == key)
        self.assertEqual(item['device'], 'auto')

    def test_release_preserves_selected_model_mapping_and_file_then_reloads(self):
        self.start()
        self.assertEqual(self.get()['idle_timeout_s'], 300)
        self.assertIs(self.get()['loaded'], False)
        key = self.load()
        self.post('model', dict(action='configure', id=key, mapping=['unbound'],
                                confirmed=True, conf=.3, iou=.4))
        contents = self.v.catalog.read_bytes()
        old = self.v.session
        self.assertIs(self.get()['loaded'], True)
        self.assert_unloaded(self.release(key), key)
        self.assert_unloaded(self.release(key), key)
        old.close.assert_called_once()
        self.assertEqual(self.v.file(key).read_bytes(), b'synthetic model')
        self.assertEqual(self.v.catalog.read_bytes(), contents)
        self.assertEqual(self.detect(key)['id'], key)
        self.assertEqual(self.factory.call_count, 2)
        self.assertTrue(self.get()['loaded'])
        self.assertEqual(self.get()['models'][0]['mapping'], ['unbound'])

    def test_release_builtin_without_deleting_package_or_selection(self):
        root = self.root / 'builtin'
        root.mkdir()
        key = 'a' * 64
        marker = root / 'approved.sha256'
        marker.write_text(key)
        self.start()
        self.assert_unloaded(self.get(), key)
        self.detect(key)
        old = self.v.session
        self.assert_unloaded(self.release(key), key)
        old.close.assert_called_once()
        self.assertEqual(marker.read_text(), key)
        self.detect(key)
        self.assertEqual(self.factory.call_count, 2)

    def test_inactive_unknown_or_invalid_id_cannot_release_current_model(self):
        self.start()
        stale = self.load()
        key = self.load(b'another synthetic model')
        worker = self.v.session
        for bad in (stale, 'f' * 64, '', None):
            with self.subTest(key=bad), self.assertRaises(vision.VisionError):
                self.release(bad)
        worker.close.assert_not_called()
        self.assertEqual(self.get()['active'], key)
        self.assertTrue(self.get()['loaded'])

    def test_polling_get_does_not_extend_timeout(self):
        self.start(idle_timeout_s=.15)
        key = self.load()
        self.detect(key)
        worker = self.v.session
        self.assertAlmostEqual(self.get()['idle_timeout_s'], .15)
        deadline = time.monotonic() + 2
        while not worker.closed.wait(.02) and time.monotonic() < deadline:
            self.get()
        self.assertTrue(worker.closed.is_set(), 'GET must not keep the model loaded')
        self.assert_unloaded(self.get(), key)
        self.assertEqual(self.detect(key)['id'], key)
        self.assertEqual(self.factory.call_count, 2)

    def test_regular_inference_resets_deadline_without_respawn(self):
        timeout = .25
        self.start(idle_timeout_s=timeout)
        key = self.load()
        worker = self.v.session
        for _ in range(6):
            self.detect(key)
            self.assertFalse(worker.closed.wait(timeout / 4))
        self.assertEqual(self.factory.call_count, 1)
        self.assertTrue(worker.closed.wait(2))
        worker.close.assert_called_once()
        self.assert_unloaded(self.get(), key)

    def test_inference_waits_for_idle_teardown_instead_of_reporting_busy(self):
        self.start(idle_timeout_s=.25)
        key = self.load()
        old = self.v.session
        entered, finish = Event(), Event()

        def slow_close():
            entered.set()
            finish.wait(3)
            old.closed.set()

        old.close.side_effect = slow_close
        with ThreadPoolExecutor(max_workers=1) as pool:
            self.assertTrue(entered.wait(2))
            job = pool.submit(self.detect, key)
            try:
                deadline = time.monotonic() + 1
                while not self.v.lock.locked() and not job.done() and time.monotonic() < deadline:
                    time.sleep(.005)
                self.assertFalse(job.done())
                self.assertTrue(self.v.lock.locked())
                self.assertEqual(self.factory.call_count, 1)
            finally:
                finish.set()
            self.assertEqual(job.result(timeout=2)['id'], key)
        self.assertEqual(self.factory.call_count, 2)
        old.close.assert_called_once()

    def test_busy_request_blocks_release_even_past_idle_timeout(self):
        timeout = .16
        self.start(idle_timeout_s=timeout)
        key = self.load()
        worker = self.v.session
        entered, finish = Event(), Event()

        def slow_inference(*args):
            entered.set()
            self.assertTrue(finish.wait(3))
            return dict(device='cuda', detections=[])

        worker.exchange.side_effect = slow_inference
        with ThreadPoolExecutor(max_workers=1) as pool:
            job = pool.submit(self.detect, key)
            try:
                self.assertTrue(entered.wait(1))
                self.assertFalse(worker.closed.wait(timeout * 1.5))
                with self.assertRaises(vision.VisionError) as error:
                    self.release(key)
                self.assertEqual(error.exception.status, 409)
                worker.close.assert_not_called()
            finally:
                finish.set()
            self.assertEqual(job.result(timeout=2)['id'], key)
        self.assertFalse(worker.closed.wait(timeout / 4))
        self.assertTrue(worker.closed.wait(2))
        worker.close.assert_called_once()
        self.assert_unloaded(self.get(), key)
