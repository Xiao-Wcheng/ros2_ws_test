"""Hardware-free checks for recording the current Abc tool rotation."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as Msg
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import pose_capture as pc
import taught_pose as taught
from test_pose_capture import T, MS, sample


class TaughtPoseTest(TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / 'pose_calibration.json'
        self.cfg, self.frames = sample()
        self.cfg['T_F_C'] = (np.array(self.cfg['T_F_G']) @ self.cfg.pop('T_G_C')).tolist()
        self.cfg.update(verified=False, reference_confirmed=True, camera_binding='match_factory')
        self.cfg['camera']['serial'] = self.cfg['camera']['rgb']['serial'] = None
        self.path.write_text(json.dumps(self.cfg))
        self.cache = Mock()
        self.cache.devices.owned.side_effect = lambda key: key == 'arm'
        self.arm = {'fresh': True, 'status': 'mode=hardware moving=0 armed=0 fault=0 controller_busy=0 idle'}
        self.cache.state.return_value = {'arm': self.arm}
        self.node = Mock()
        self.publisher = Msg(node_name='arm', node_namespace='/', endpoint_gid=b'driver')
        self.node.get_publishers_info_by_topic.return_value = [self.publisher]
        self.clock = self.node.get_clock.return_value.now.return_value
        self.clock.nanoseconds = T-50*MS
        self.capture = pc.Capture(self.node, self.cache, self.cfg, None, None)

    def send(self):
        self.clock.nanoseconds = T + 50*MS
        for key in ('tool', 'offset', 'color'):
            for msg in self.frames[key].values():
                self.capture.receive(key, msg)

    def record(self, after_send=None):
        def feed(timeout):
            self.send()
            if after_send:
                after_send()
        with patch.object(self.capture.cv, 'wait', side_effect=feed):
            return taught.record(self.capture, self.path)

    def test_fresh_arm_only_and_saved_rotation(self):
        self.assertIn('等待', taught.available(self.capture))
        rotation = self.record()
        self.assertEqual(taught.available(self.capture), '')
        np.testing.assert_allclose(rotation, [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-12)
        self.assertEqual(json.loads(self.path.read_text()),
                         dict(self.cfg, R_taught=rotation, taught_source='recorded'))
        self.assertIsNone(self.capture.queues)
        self.assertEqual([self.path], list(self.path.parent.iterdir()))
        self.clock.nanoseconds += pc.MAX_AGE
        self.assertTrue(taught.available(self.capture))

    def test_capture_updates_live_reference_and_rejects_stale_revision(self):
        previous = self.capture.taught_revision()
        with patch.object(pc, 'CONFIG', self.path), patch.object(
                self.capture.cv, 'wait', side_effect=lambda _: self.send()):
            self.capture.record(previous)
            self.assertEqual(self.capture.cfg, json.loads(self.path.read_text()))
            self.assertEqual(self.capture.profile()['taught']['source'], 'recorded')
            self.assertNotEqual(self.capture.taught_revision(), previous)
            with self.assertRaisesRegex(ValueError, '已更新'):
                self.capture.record(previous)

    def test_refuses_external_moving_and_duplicate_arm_sources(self):
        self.cache.devices.owned.side_effect = lambda _: False
        self.assertIn('机械臂', taught.available(self.capture))
        with self.assertRaisesRegex(ValueError, '连接'):
            self.record()
        self.cache.devices.owned.side_effect = lambda name: name == 'arm'
        self.node.get_publishers_info_by_topic.return_value = [self.publisher, self.publisher]
        with self.assertRaisesRegex(ValueError, '不唯一'):
            self.record()
        self.node.get_publishers_info_by_topic.return_value = [self.publisher]
        self.arm['status'] = 'mode=hardware moving=1 armed=0 fault=0 controller_busy=0 idle'
        with self.assertRaisesRegex(ValueError, '停稳'):
            self.record()
        self.assertEqual(json.loads(self.path.read_text()), self.cfg)

    def test_rejects_source_change_and_changed_file(self):
        with self.assertRaisesRegex(ValueError, '来源'):
            self.record(lambda: setattr(self.publisher, 'endpoint_gid', b'changed'))
        self.clock.nanoseconds = T-50*MS
        changed = dict(self.cfg, R_taught=np.diag([-1, -1, 1]).tolist())
        with self.assertRaisesRegex(ValueError, '已变化'):
            self.record(lambda: self.path.write_text(json.dumps(changed)))
        self.assertEqual(json.loads(self.path.read_text()), changed)
        self.assertEqual([self.path], list(self.path.parent.iterdir()))
        with self.assertRaisesRegex(ValueError, '已变化'):
            self.record()

    def test_requires_matching_base_frame_offset_and_stillness(self):
        for key, field, value in [('tool', 'x', .42), ('offset', 'x', .1), ('tool', 'frame', 'camera')]:
            with self.subTest(key=key, field=field):
                self.clock.nanoseconds = T-50*MS
                msg = self.frames[key][T+25*MS]
                obj, attr = (msg.header, 'frame_id') if field == 'frame' else (msg.pose.position, field)
                with patch.object(obj, attr, value), self.assertRaises(ValueError):
                    self.record()
                self.assertEqual(json.loads(self.path.read_text()), self.cfg)

    def test_timeout_never_reuses_old_data(self):
        self.send()
        with patch.object(taught, 'time') as clock:
            clock.monotonic.side_effect = [0., .1, 3.]
            with self.assertRaisesRegex(ValueError, '同步'):
                self.record()
        self.assertIsNone(self.capture.queues)
        self.assertEqual(json.loads(self.path.read_text()), self.cfg)

    def test_failed_write_keeps_original_and_removes_temporary_file(self):
        with patch.object(taught.os, 'replace', side_effect=OSError()), self.assertRaises(ValueError):
            self.record()
        self.assertEqual(json.loads(self.path.read_text()), self.cfg)
        self.assertEqual([self.path], list(self.path.parent.iterdir()))
