"""Run python3 -B -m unittest discover -s test -p test_telemetry.py. No sockets or ROS."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as Msg
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from studio_bridge import HOST, PORT, Handler, response_for
from telemetry import JOINTS, Telemetry, as_jpeg, as_png, binding, grid, joints, sample_age, scan_xy, xyz_yaw


class StudioTelemetryTest(unittest.TestCase):
    def setUp(self):
        self.now = 123.0
        self.cache = Telemetry('/camera/color/image_raw', 'base_footprint', lambda: self.now)

    def test_routes_are_explicit_and_read_only(self):
        self.assertEqual((HOST, PORT), ('127.0.0.1', 8765))
        self.assertEqual([m for m in dir(Handler) if m.startswith('do_')], ['do_GET'])
        route = lambda path: response_for(path, self.cache)
        self.assertEqual(route('/'), route('/ui/index.html'))
        self.assertEqual(route('/controls.js'), route('/ui/controls.js'))
        for path in ['/', '/ui/studio.css', '/src/studio.js', '/resources/model.js', '/src/slab.js']:
            self.assertEqual(route(path)[0], 200)
        for path in ['/api/move', '/src/../telemetry.py', '/ui', '/studio_bridge.py']:
            self.assertEqual(route(path)[0], 404)
        for path in ['/api/map', '/api/frame.jpg']:
            self.assertEqual(route(path)[0], 503)
        state = json.loads(route('/api/state?t=123')[2])
        self.assertEqual(state.pop('source'), 'ros2')
        for item in state.values():
            self.assertFalse(item['fresh'])
            self.assertIsNone(item['age_s'])
        self.assertEqual(state['arm']['q'], [])
        self.assertIsNone(state['binding']['trigger'])

    def test_timestamp_and_receipt_expiration_are_independent(self):
        age = sample_age(Msg(sec=9, nanosec=200000000), 10**10, 'camera')
        self.cache.put('camera', age, width=2, height=1, jpeg=b'frame')
        self.assertEqual(response_for('/api/frame.jpg?seq=1', self.cache)[2], b'frame')
        self.assertNotIn('jpeg', self.cache.state()['camera'])
        self.now += .21
        self.assertEqual(response_for('/api/frame.jpg', self.cache)[0], 503)
        self.assertFalse(self.cache.state()['camera']['fresh'])
        for sec, ns in [(0, 0), (8, 0), (10, 1), (9, 10**9)]:
            with self.assertRaises(ValueError):
                sample_age(Msg(sec=sec, nanosec=ns), 10**10, 'scan')

    def test_padded_rgb_and_bgr_to_jpeg(self):
        try:
            import cv2
            import numpy as np
        except ImportError:
            self.skipTest('JPEG requires python3-opencv and python3-numpy')
        for encoding, red in [('rgb8', b'\xff\0\0'), ('bgr8', b'\0\0\xff')]:
            msg = Msg(width=12, height=8, step=40, encoding=encoding,
                      data=(red*12 + b'pad!')*8)
            image = cv2.imdecode(np.frombuffer(as_jpeg(msg), np.uint8), cv2.IMREAD_COLOR)
            self.assertEqual(image.shape, (8, 12, 3))
            self.assertGreater(image[:, :, 2].min(), 245)
            self.assertLess(image[:, :, :2].max(), 10)
            msg.step = 33
            with self.assertRaises(ValueError):
                as_jpeg(msg)
            msg.step, msg.encoding = 40, '16UC1'
            with self.assertRaises(ValueError):
                as_jpeg(msg)

    def test_lossless_image_matches_padded_ros_pixels(self):
        try:
            import cv2
            import numpy as np
        except ImportError:
            self.skipTest('PNG requires python3-opencv and python3-numpy')
        expected = np.arange(1280*720*3, dtype=np.uint8).reshape(720, 1280, 3)
        for encoding, image in [('rgb8', expected[:, :, ::-1]), ('bgr8', expected)]:
            padded = np.pad(image.reshape(720, -1), ((0, 0), (0, 5)), constant_values=123)
            msg = Msg(width=1280, height=720, step=padded.shape[1],
                      encoding=encoding, data=padded.tobytes())
            png = as_png(msg)
            self.assertTrue(png.startswith(b'\x89PNG'))
            decoded = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
            np.testing.assert_array_equal(decoded, expected)
            msg.encoding = 'mono8'
            with self.assertRaises(ValueError):
                as_png(msg)

    def test_only_latest_frame_retains_raw_and_public_state_stays_serializable(self):
        raw_a, raw_b = object(), object()
        self.cache.put('camera', jpeg=b'A', stamp_ns='101', raw=raw_a)
        frozen = self.cache.frame_sample()
        self.cache.put('camera', jpeg=b'B', stamp_ns='202', raw=raw_b)
        current = self.cache.frame_sample()
        self.assertIs(frozen['raw'], raw_a)
        self.assertEqual((frozen['seq'], frozen['stamp_ns'], frozen['jpeg']), (1, '101', b'A'))
        self.assertIs(current['raw'], raw_b)
        self.assertEqual((current['seq'], current['stamp_ns'], current['jpeg']), (2, '202', b'B'))
        self.assertNotIn('raw', self.cache.frame_sample(1))
        self.assertEqual(response_for('/api/frame.jpg?seq=1', self.cache)[2], b'A')
        self.assertNotIn('raw', json.loads(response_for('/api/state', self.cache)[2])['camera'])
        self.now += 1.01
        self.assertIsNone(self.cache.frame_sample())
        self.cache.put('camera', jpeg=b'C', stamp_ns='303', raw=raw_a)
        self.cache.invalidate('camera')
        self.assertIsNone(self.cache.frame_sample())

    def test_frame_sequence_and_ros_stamp_survive_newer_arrivals(self):
        stamp = '1797936258438041234'
        self.cache.put('camera', age=.7, jpeg=b'A', stamp_ns=stamp)
        cam = self.cache.state()['camera']
        self.assertEqual(cam['stamp_ns'], stamp)
        path = '/api/frame.jpg?seq=' + str(cam['seq'])
        self.cache.put('camera', jpeg=b'B', stamp_ns='1797936259138041234')
        headers = {}
        self.assertEqual(response_for(path, self.cache, headers), (200, 'image/jpeg', b'A'))
        self.assertEqual(headers['X-Frame-Seq'], str(cam['seq']))
        self.assertEqual(headers['X-ROS-Stamp-Ns'], stamp)
        self.assertEqual(response_for('/api/frame.jpg', self.cache)[2], b'B')
        for seq in ('0', '1&seq=2', 'bad', '-1'):
            self.assertEqual(response_for('/api/frame.jpg?seq='+seq, self.cache)[0], 400)
        self.now += .31
        self.assertEqual(response_for(path, self.cache)[0], 503)
        self.assertEqual(response_for('/api/frame.jpg?seq=2', self.cache)[2], b'B')
        self.cache.invalidate('camera')
        self.assertEqual(response_for('/api/frame.jpg?seq=2', self.cache)[0], 503)

    def test_evicted_camera_sequences_never_fall_through_to_latest(self):
        for n in range(40):
            self.cache.put('camera', jpeg=bytes([n]))
        self.assertEqual(response_for('/api/frame.jpg?seq=1', self.cache)[0], 503)
        self.assertEqual(self.cache.frame(), bytes([39]))

    def test_scan_laser_offset_yaw_and_invalid_ranges(self):
        mount = xyz_yaw(Msg(x=-.14, y=0., z=.6), Msg(x=0, y=0, z=1., w=0.))
        msg = Msg(range_min=.12, range_max=8., angle_min=0., angle_increment=math.pi/2,
                  ranges=[1., 2., math.nan, math.inf, .11, 8.1])
        self.assertEqual(scan_xy(msg, mount), [[-1.14, 0.], [-.14, -2.]])
        msg.ranges = [math.nan, math.inf, 0]
        with self.assertRaises(ValueError):
            scan_xy(msg, mount)
        with self.assertRaises(ValueError):
            xyz_yaw(Msg(x=0, y=1, z=0), Msg(x=0, y=0, z=0, w=0))

    def test_map_preserves_occupancy_values_origin_and_row_order(self):
        origin = Msg(position=Msg(x=-2., y=-1., z=0.), orientation=Msg(x=0, y=0, z=0, w=1))
        msg = Msg(header=Msg(frame_id='map'), data=[-1, 0, 50, 100],
                  info=Msg(width=2, height=2, resolution=.05, origin=origin))
        self.cache.put('map', **grid(msg))
        body = json.loads(response_for('/api/map', self.cache)[2])
        self.assertEqual(body['seq'], self.cache.state()['map']['seq'])
        self.assertEqual(body['data'], msg.data)
        self.assertEqual(body['origin'], [-2., -1., 0.])
        self.assertNotIn('data', self.cache.state()['map'])
        self.now += 8.1
        self.assertEqual(response_for('/api/map', self.cache)[0], 503)
        for data in ([0], [-1, 0, 0, 101]):
            msg.data = data
            with self.assertRaises(ValueError):
                grid(msg)

    def test_trace_does_not_connect_unrelated_frames_or_gaps(self):
        def move(x, frame):
            self.cache.put('pose', x=x, y=2., yaw=0., frame=frame)
            return self.cache.state()['pose']['path']
        self.assertEqual(move(1., 'odom'), [[1., 2.]])
        self.assertEqual(move(1.001, 'odom'), [[1., 2.]])
        self.assertEqual(move(2., 'odom'), [[1., 2.], [2., 2.]])
        self.assertEqual(move(4., 'map'), [[4., 2.]])
        self.now += 1.1
        self.assertEqual(self.cache.state()['pose']['path'], [])
        self.assertEqual(move(5., 'map'), [[5., 2.]])

    def test_joint_order_full_turn_and_invalid_samples(self):
        sample = Msg(name=JOINTS[::-1], position=[math.tau, 0, .2, 1, .3, -1.])
        self.assertEqual(joints(sample), [-1., .3, 1, .2, 0, math.tau])
        for names, positions in [(JOINTS, [0.]*5), (JOINTS, [math.nan]*6),
                                 (JOINTS, [4.]*6), (('joint1',)*6, [0.]*6)]:
            with self.assertRaises(ValueError):
                joints(Msg(name=names, position=positions))

    def test_mock_duplicate_fault_or_stale_status_never_yields_measured_angles(self):
        q = [0.] * 6
        self.cache.put('arm', source=1, q=q)

        def status(mode='hardware', source=1, fault=0):
            self.cache.put('status', source=source, text=(
                f'mode={mode} moving=0 armed=0 fault={fault} controller_busy=0 state=ready'))
            return self.cache.state()['arm']
        self.assertEqual(status('mock')['q'], [])
        self.assertEqual(status(source=2)['q'], [])
        self.assertEqual(status(fault=1)['q'], [])
        self.assertEqual(status()['q'], q)
        self.now += .51
        self.cache.put('arm', source=1, q=q)
        self.assertFalse(self.cache.state()['arm']['fresh'])
        self.assertTrue(status()['fresh'])
        self.cache.invalidate('arm')
        self.assertEqual(self.cache.state()['arm']['q'], [])

    def test_trigger_low_does_not_imply_completion_or_a_live_plc(self):
        msg = Msg(phase=5, mode='trigger_only', trigger_only=True, feedback_valid=True,
                  trigger=False, needs_initial_check=False, detail='check result')
        self.cache.put('binding', **binding(msg))
        self.cache.put('plc', status='DISCONNECTED')
        state = self.cache.state()
        self.assertEqual(state['binding']['phase'], 'UNCONFIRMED')
        self.assertIs(state['binding']['trigger'], False)
        self.assertNotIn('done', state['binding'])
        self.assertEqual(state['plc']['status'], 'DISCONNECTED')
        msg.feedback_valid = False
        self.assertIsNone(binding(msg)['trigger'])
        self.now += 2.1
        self.assertIsNone(self.cache.state()['binding']['trigger'])
        self.now += 3.
        self.assertIsNone(self.cache.state()['plc']['status'])


if __name__ == '__main__':
    unittest.main()
