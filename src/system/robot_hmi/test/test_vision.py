"""Real HTTP + a two-class synthetic ONNX detector, no device or ROS required."""
import http.client
from contextlib import closing
import importlib.util
from io import BytesIO
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import patch

HMI = Path(__file__).resolve().parents[1]
PERCEPTION = HMI.parents[1] / 'perception'
sys.path.insert(0, str(HMI))
import studio_bridge as bridge
from telemetry import Telemetry


class Routes(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.home = Path(temp.name)
        env = patch.dict(os.environ, {'G_ROBOT_MODELS': str(self.home / 'models'),
                                      'G_ROBOT_VISION_PYTHON': sys.executable})
        env.start()
        self.addCleanup(env.stop)
        self.server = bridge.ThreadingHTTPServer((bridge.HOST, 0), bridge.StudioHandler)
        port = patch.object(bridge, 'PORT', self.server.server_port)
        port.start()
        self.addCleanup(port.stop)
        self.server.cache = Telemetry('/color', 'base')
        self.addCleanup(self.server.server_close)
        if hasattr(bridge, 'Vision'):
            self.server.vision = bridge.Vision()
            self.addCleanup(self.server.vision.close)
        threading.Thread(target=self.server.serve_forever, kwargs={'poll_interval': .02},
                         daemon=True).start()
        self.addCleanup(self.server.shutdown)

    def request(self, path='', body=None, mime=None, expected=200, origin=None):
        conn = http.client.HTTPConnection(bridge.HOST, bridge.PORT, timeout=50)
        self.addCleanup(conn.close)
        if isinstance(body, dict):
            body = json.dumps(body).encode()
        headers = {'Origin': origin or f'http://{bridge.HOST}:{bridge.PORT}',
                   'X-Studio-Request': 'vision', 'Content-Type': mime or 'application/json'}
        conn.request('GET' if body is None else 'POST', '/api/vision'+path, body, headers)
        res = conn.getresponse()
        raw = res.read()
        self.assertEqual(res.status, expected, raw[:250])
        return json.loads(raw)


class RoutesTest(Routes):
    def test_offline_mode_only_marks_standalone_html(self):
        for offline in (False, True):
            self.server.offline = offline
            for url in ('/', '/ui/index.html'):
                with closing(http.client.HTTPConnection(bridge.HOST, bridge.PORT, timeout=4)) as conn:
                    conn.request('GET', url)
                    response = conn.getresponse()
                    self.assertEqual(response.status, 200)
                    self.assertEqual(b'data-offline="true"' in response.read(), offline)

    def test_private_samples_are_never_http_sources(self):
        for name in ('sample', 'sample_2'):
            self.request('/detect?source=' + name + '&id=test', b'', 'image/png', 400)

    def test_empty_catalog_and_same_origin_required(self):
        self.assertEqual(self.request()['models'], [])
        self.request('/model', {}, origin='http://elsewhere.invalid', expected=403)
        self.request('/import?name=private.pt', b'invalid', 'application/octet-stream', 400)
        self.request('/import?name=..%2Fbad.onnx', b'invalid', 'application/octet-stream', 400)
        self.request('/model', {'id': '../bad', 'action': 'delete'}, expected=400)
        self.request('/model', {'action': 'train'}, expected=400)
        self.assertEqual(self.request()['active'], None)

    def test_studio_serves_vision_assets(self):
        for url in ('/vision.js', '/ui/vision.css'):
            self.assertEqual(bridge.response_for(url, None)[0], 200)


@unittest.skipUnless(all(importlib.util.find_spec(pkg) for pkg in
                         ('onnx', 'onnxruntime', 'numpy', 'PIL')), 'requires Studio ONNX runtime')
class Inference(Routes):
    def setUp(self):
        super().setUp()
        from PIL import Image
        sys.path.insert(0, str(PERCEPTION / 'robot_vision/test'))
        from test_vision_detector import fixture
        file = self.home / 'fixture.onnx'
        fixture(file)
        self.model = file.read_bytes()
        self.mime = 'application/octet-stream'
        buf = BytesIO()
        Image.new('RGB', (160, 90), 'white').save(buf, 'JPEG')
        self.frame = buf.getvalue()

    def test_import_switch_rollback_persist_mapping_delete(self):
        first = self.request('/import?name=one.onnx', self.model, self.mime)
        key = first['active']
        self.assertEqual(first['models'][0]['names'], ['unbound', 'bound'])
        self.request('/import?name=bad.onnx', b'bad model', self.mime, 400)
        self.assertEqual(self.request()['active'], key)
        path = '/detect?source=file&id='+key
        result = self.request(path, self.frame, 'image/jpeg')
        self.assertEqual([d['state'] for d in result['detections']], ['unknown']*2)
        self.assertEqual([round(v) for v in result['detections'][0]['center']], [50, 45])
        config = dict(action='configure', id=key, mapping=['bound', 'unbound'],
                      confirmed=True, conf=.4, iou=.5)
        self.request('/model', dict(config, conf=float('nan')), expected=400)
        self.request('/model', dict(config, mapping=['bound']), expected=400)
        self.request('/model', config)
        self.server.vision.close()
        self.server.vision = bridge.Vision()
        self.addCleanup(self.server.vision.close)
        self.assertEqual(self.request()['active'], key)
        self.assertEqual(self.request(path, self.frame, 'image/jpeg')['detections'][0]['state'], 'bound')
        other = self.request('/import?name=two.onnx', self.model+b'\x32\x01x', self.mime)
        self.assertNotEqual(other['active'], key)
        self.request(path, self.frame, 'image/jpeg', 409)
        self.request('/model', dict(action='activate', id=key))
        self.request('/model', dict(action='delete', id=key))
        self.assertIsNone(self.request()['active'])
        self.assertEqual(len(self.request()['models']), 1)

    def test_image_sources_request_new_ros_frame_and_keep_its_metadata(self):
        key = self.request('/import?name=two.onnx', self.model, self.mime)['active']
        path = '/detect?source=ros&id='+key
        self.request('/detect?source=sim&id='+key, b'not an image', 'image/png', 400)
        self.request('/detect?source=sim&id='+key, self.frame, 'image/jpeg')
        self.request(path, self.frame, 'image/jpeg', 400)
        self.server.cache.put('camera', jpeg=self.frame, stamp_ns='1')
        self.request(path, b'', expected=503)
        timer = threading.Timer(.12, self.server.cache.put, args=('camera',),
                                kwargs={'jpeg': self.frame, 'stamp_ns': '2'})
        timer.start()
        try:
            result = self.request(path, b'')
            self.assertEqual((result['stamp_ns'], result['seq']), ('2', 2))
            self.assertTrue(result['image'].startswith('data:image/jpeg;base64,'))
        finally:
            timer.join()
