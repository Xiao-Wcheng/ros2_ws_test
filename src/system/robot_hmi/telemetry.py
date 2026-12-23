"""ROS-independent validation and short-lived Studio samples.

Points are in base_frame metres. Poses/traces retain their actual TF frame.
The project's odom may be axis-constrained or nominal. This is a display,
not a physical standstill, task completion or position-quality measurement.
"""

import math
import re
import threading
import time
from collections import deque

JOINTS = tuple(f'joint{i}' for i in range(1, 7))
PHASES = ('IDLE', 'WAIT_BUSY', 'BUSY', 'SUCCEEDED', 'FAULT',
          'UNCONFIRMED', 'OPERATOR_CONFIRMED')
TTL = {'scan': 1., 'pose': 1., 'camera': 1., 'map': 8., 'arm': .5,
       'status': .5, 'binding': 2., 'plc': 5.}


def sample_age(stamp, now_ns, key):
    if not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError('Bad nanoseconds')
    ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    age = (now_ns - ns) / 1e9
    if ns <= 0 or not 0 <= age <= TTL[key]:
        raise ValueError('Stale or future sample')
    return age


def xyz_yaw(position, quat):
    x, y, z, w = quat.x, quat.y, quat.z, quat.w
    if (not all(map(math.isfinite, (position.x, position.y, position.z, x, y, z, w)))
            or abs(math.hypot(x, y, z, w) - 1) > 1e-3
            or abs(x) + abs(y) > 1e-3):
        raise ValueError('Expected a planar transform')
    return position.x, position.y, math.atan2(2*w*z, w*w-z*z)


def scan_xy(msg, mount):
    x, y, yaw = mount
    if (not all(map(math.isfinite, (x, y, yaw, msg.range_min, msg.range_max,
                                   msg.angle_min, msg.angle_increment)))
            or not 0 <= msg.range_min < msg.range_max or not msg.angle_increment
            or not 0 < len(msg.ranges) <= 65536):
        raise ValueError('Invalid laser scan')
    pts = []
    for i, r in enumerate(msg.ranges):
        if math.isfinite(r) and r > 0 and msg.range_min <= r <= msg.range_max:
            a = yaw + msg.angle_min + i * msg.angle_increment
            pts.append([round(x + r * math.cos(a), 4), round(y + r * math.sin(a), 4)])
    if not pts:
        raise ValueError('No usable returns')
    return pts


def grid(msg):
    info = msg.info
    size = info.width * info.height
    if (not msg.header.frame_id or min(info.width, info.height) < 1
            or size > 4_000_000 or size != len(msg.data)
            or not math.isfinite(info.resolution) or info.resolution <= 0
            or min(msg.data) < -1 or max(msg.data) > 100):
        raise ValueError('Invalid occupancy grid')
    return dict(frame=msg.header.frame_id, width=info.width, height=info.height,
                resolution=info.resolution, data=list(msg.data),
                origin=xyz_yaw(info.origin.position, info.origin.orientation))


def as_jpeg(msg):
    """Convert ROS raw Image rows, respecting row padding; no cv_bridge required."""
    import cv2
    import numpy as np

    w, h, stride = msg.width, msg.height, msg.step
    if (msg.encoding not in ('rgb8', 'bgr8') or min(w, h) <= 0 or w*h > 12_000_000
            or stride < w*3 or stride*h != len(msg.data)):
        raise ValueError('Invalid RGB/BGR layout')
    try:
        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, stride)
        bgr = rows[:, :w*3].reshape(h, w, 3)
        if msg.encoding == 'rgb8':
            bgr = cv2.cvtColor(bgr, cv2.COLOR_RGB2BGR)
        ok, image = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])
    except cv2.error as exc:
        raise ValueError('Invalid image') from exc
    if not ok:
        raise ValueError('JPEG encoding failed')
    return image.tobytes()


def joints(msg):
    names = list(msg.name)
    if len(names) != 6 or len(msg.position) != 6 or set(names) != set(JOINTS):
        raise ValueError('Incomplete or duplicate joints')
    q = [msg.position[names.index(j)] for j in JOINTS]
    # Controller profile in robot_description/urdf/common/arm_limits.xacro.
    for i, (v, maximum) in enumerate(zip(q, (178, 178, 145, 178, 178, 360))):
        if not math.radians(-360 if i == 5 else -178) <= v <= math.radians(maximum):
            raise ValueError('Joint outside controller limits')
    return q


def binding(msg):
    if (not 0 <= msg.phase < len(PHASES)
            or msg.mode not in ('trigger_only', 'hardware', 'observe', 'mock_trigger_only', 'mock')
            or msg.trigger_only != msg.mode.endswith('trigger_only')):
        raise ValueError('Unknown binding state')
    # M62.0 is a single trigger. Never infer completion or interlocks from it.
    return dict(mode=msg.mode, phase=PHASES[msg.phase], trigger_only=msg.trigger_only,
                feedback_valid=msg.feedback_valid, needs_initial_check=msg.needs_initial_check,
                trigger=msg.trigger if msg.feedback_valid else None, detail=msg.detail[:512])


class Telemetry:
    """A single ROS writer, multiple HTTP readers. Published values stay immutable."""

    def __init__(self, image_topic, base_frame, clock=time.monotonic):
        self.clock, self.image_topic, self.base_frame = clock, image_topic, base_frame
        self.lock = threading.RLock()
        self.cache = {}
        self.seq = 0
        self.path = deque(maxlen=600)
        # State and JPEG are separate requests. Keep the last few compressed
        # frames by reference so a concurrent arrival cannot relabel an image.
        self.frames = deque(maxlen=8)

    def invalidate(self, key):
        with self.lock:
            self.cache.pop(key, None)
            if key == 'camera':
                self.frames.clear()

    def put(self, key, age=0., **values):
        with self.lock:
            if key in ('map', 'camera'):
                self.seq += 1
                values['seq'] = self.seq
            if key == 'pose':
                prev, _ = self._get(key, self.clock())
                if not prev or prev['frame'] != values['frame']:
                    self.path.clear()
                xy = [values['x'], values['y']]
                if not self.path or math.dist(xy, self.path[-1]) >= .01:
                    self.path.append(xy)
                values['path'] = list(self.path)
            self.cache[key] = (self.clock() - age, values)
            if key == 'camera':
                self.frames.append(self.cache[key])

    def _get(self, key, now):
        if key not in self.cache:
            return None, None
        ts, item = self.cache[key]
        age = now - ts
        return (item if 0 <= age <= TTL[key] else None), round(age, 3)

    def frame_sample(self, seq=None):
        with self.lock:
            for ts, item in reversed(self.frames):
                if seq is None or item['seq'] == seq:
                    return item if 0 <= self.clock() - ts <= TTL['camera'] else None
        return None

    def frame(self):
        item = self.frame_sample()
        return item and item['jpeg']

    def map(self):
        with self.lock:
            item, _ = self._get('map', self.clock())
            return item

    def state(self):
        now = self.clock()
        with self.lock:
            values = {k: self._get(k, now) for k in TTL}
        result = dict(source='ros2')
        defaults = {
            'camera': dict(topic=self.image_topic, seq=None, stamp_ns=None, width=None, height=None),
            'scan': dict(frame=self.base_frame, points=[], raw=False),
            'map': dict(seq=None, frame=None),
            'pose': dict(frame=None, x=None, y=None, yaw=None, path=[]),
            'plc': dict(status=None),
            'binding': dict(mode=None, phase=None, trigger_only=None, feedback_valid=False,
                            needs_initial_check=None, trigger=None, detail=None)}
        for key, view in defaults.items():
            item, age = values[key]
            if item:
                view.update({k: item[k] for k in view if k in item})
            result[key] = dict(view, fresh=item is not None, age_s=age)

        # Mock status can be shown as a diagnostic only, never as measured angles.
        status, status_age = values['status']
        sample, sample_age_s = values['arm']
        text = status['text'] if status else None
        match = re.match(r'mode=(hardware|mock) ', text or '')
        mode = match[1] if match else 'unknown'
        healthy = bool(sample and status and sample['source'] == status['source']
                       and re.fullmatch(r'mode=hardware moving=[01] armed=[01] fault=0 '
                                        r'controller_busy=[01] state=.+', text)
                       and ' error=' not in text)
        result['arm'] = dict(mode=mode, status=text, fresh=healthy,
                             age_s=sample_age_s, status_age_s=status_age,
                             q=sample['q'] if healthy else [])
        return result
