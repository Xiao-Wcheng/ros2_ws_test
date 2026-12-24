"""One stationary, timestamp-bracketed D435i observation. Never commands motion."""
import hashlib
import json
from pathlib import Path
import re
import threading
import time

import camera_binding
from telemetry import as_png

CONFIG = Path(__file__).resolve().parent / 'config' / 'pose_calibration.json'
CAMERA = '/camera/camera/'
IMAGE = {'color': CAMERA + 'color/image_raw',
         'left': CAMERA + 'infra1/image_rect_raw', 'right': CAMERA + 'infra2/image_rect_raw'}
INFO = {key + '_info': topic.rpartition('/')[0] + '/camera_info' for key, topic in IMAGE.items()}
ARM = {'tool': '/arm/base_abc_pose', 'offset': '/arm/abc_offset'}
TOPICS = {**IMAGE, **INFO, **ARM}
LABELS = {'color': '彩色图', 'left': '左红外图', 'right': '右红外图',
          'color_info': '彩色相机参数', 'left_info': '左红外参数', 'right_info': '右红外参数',
          'tool': 'Base 下的 Abc 位姿', 'offset': 'Abc 工具偏移'}
# Arrival time is never substituted for a missing acquisition stamp.
MAX_SKEW = 12_000_000
MAX_ARM_GAP = 120_000_000
MAX_AGE = 300_000_000


def _require(ok, reason):
    if not ok:
        raise ValueError(reason)


def _rotation(value):
    import numpy as np
    m = np.asarray(value, dtype=float)
    _require(m.shape == (3, 3) and np.isfinite(m).all()
             and np.allclose(m.T @ m, np.eye(3), atol=1e-9, rtol=0)
             and abs(np.linalg.det(m) - 1) < 1e-9, '旋转矩阵无效')
    return m


def _transform(value):
    import numpy as np
    m = np.asarray(value, dtype=float)
    _require(m.shape == (4, 4) and np.isfinite(m).all()
             and np.allclose(m[3], [0, 0, 0, 1], atol=1e-8, rtol=0)
             and np.linalg.norm(m[:3, 3]) < 2, '标定变换无效，请检查矩阵与米制单位')
    _rotation(m[:3, :3])
    return m


def _handeye(cfg):
    """Return the declared RGB optical transform without changing its reference."""
    keys = [k for k in ('T_F_C', 'T_G_C') if k in cfg]
    _require(len(keys) == 1, '请只配置 T_F_C 或 T_G_C 中的一项')
    _require(all(cfg.get(k, 'm') == 'm' for k in ('unit', 'translation_unit')),
             '现场手眼平移量须为米')
    key = keys[0]
    return key, _transform(cfg[key])


def _read_site(path):
    cfg = json.loads(path.read_text(encoding='utf-8-sig'))
    _require(isinstance(cfg, dict) and cfg.get('frame') == 'Base' and cfg.get('tool') == 'Abc'
             and 'T_B_C' not in cfg and 'capture_state' not in cfg,
             '需要 Base / Abc 标定，不能使用历史采集位姿')
    _transform(cfg['T_F_G'])
    _handeye(cfg)
    return cfg


def _complete(value):
    if isinstance(value, dict):
        return bool(value) and all(_complete(v) for v in value.values())
    if isinstance(value, list):
        return bool(value) and all(_complete(v) for v in value)
    return value is not None and value != ''


def _pending_reason(cfg):
    fields = [('camera', '相机参数'), ('stereo', '双目参数'),
              ('R_taught', '示教姿态'), ('source_metadata', '红外配准信息'),
              ('depth_settings', '深度设置')]
    missing = [label for key, label in fields if not _complete(cfg.get(key))]
    stereo = cfg.get('stereo')
    if not isinstance(stereo, dict) or not _complete(stereo.get('baseline_m')):
        missing.insert(1, '双目基线')
    return '现场标定待核验' + ('，请补齐' + '、'.join(missing) if missing else '，请核对相机和工具配置')


def load_site(cache):
    """Expose just the validated matrix to local preview. Never arm capture here."""
    cache.handeye = None
    if not CONFIG.is_file():
        cache.pose_unavailable = '缺少现场标定 config/pose_calibration.json，无法生成 Base / Abc 位姿'
        return None
    try:
        cfg = _read_site(CONFIG)
        key, matrix = _handeye(cfg)
    except (ImportError, KeyError, OSError, TypeError, ValueError, OverflowError, RecursionError):
        cache.pose_unavailable = '手眼配置无效，请核对矩阵、方向和单位'
        return None
    cache.handeye = dict(reference=key, unit='m', matrix=matrix.tolist())
    if camera_binding.automatic(cfg) and cfg.get('reference_confirmed') is True:
        return cfg
    if cfg.get('verified') is not True:
        cache.pose_unavailable = _pending_reason(cfg)
        return None
    return cfg


def calibration(path=CONFIG):
    """Validate a complete site file independently of ROS."""
    return _verified(_read_site(path))


def _verified(cfg):
    _require(cfg.get('verified') is True, '现场标定尚未核验')

    return _validate_parameters(cfg)


def _reference(cfg):
    # Anonymous reference records require a live factory match, never a made-up serial.
    if not camera_binding.automatic(cfg):
        return _verified(cfg)
    _require(cfg.get('reference_confirmed') is True, '尚未确认参考标定')
    _require(cfg['camera']['intrinsics_source'] == 'custom_opencv', '缺少自定义 RGB 标定')
    return _validate_parameters(cfg, reference=True)


def _validate_parameters(cfg, *, reference=False):
    import numpy as np
    fields = cfg
    serial = cfg['camera']['serial']
    rgb_serial = cfg['camera']['rgb']['serial']
    if reference and serial is None and rgb_serial is None:
        camera = dict(cfg['camera'])
        del camera['serial']
        camera['rgb'] = {k: v for k, v in camera['rgb'].items() if k != 'serial'}
        fields = dict(cfg, camera=camera)
    else:
        _require(isinstance(serial, str) and re.fullmatch('[0-9]{6,24}', serial)
                 and rgb_serial == serial, '相机序列号无效或不匹配')
    _require(_complete(fields), '现场标定仍有未填写的参数')
    _rotation(cfg['R_taught'])
    _require(cfg['engineering_axes'] == {'a_G': {'value': [0, 0, 1]}, 'n_B': {'value': [0, 0, 1]}},
             '请核对枪口轴和基座上方向')
    for name in ('camera', 'stereo', 'source_metadata', 'depth_settings'):
        _require(isinstance(cfg[name], dict) and cfg[name], f'缺少 {name}')
    for name in ('factory_rgb', 'rgb', 'depth'):
        item = cfg['camera'][name]
        size = (640, 480) if name == 'depth' else (1280, 720)
        k = np.asarray(item['K'], dtype=float)
        _require((item['width'], item['height']) == size and k.shape == (3, 3)
                 and len(item['coeffs']) == 5 and np.isfinite(item['coeffs']).all()
                 and np.isfinite(k).all() and min(k[0, 0], k[1, 1]) > 0, '请核对相机分辨率及内参')
    _require(0 < cfg['stereo']['baseline_m'] < 1, '双目基线必须以米为单位')
    for k in ('left', 'right'):
        item = cfg['stereo'][k]
        _require((item['width'], item['height']) == (640, 480)
                 and len(item['coeffs']) == 5 and np.isfinite(item['coeffs']).all()
                 and min(item['fx'], item['fy']) > 0 and
                 all(np.isfinite(item[x]) for x in ('fx', 'fy', 'cx', 'cy')), '红外内参不完整')
    json.dumps(cfg, allow_nan=False)
    return cfg


def _stamp(msg):
    ts = msg.header.stamp
    _require(ts.sec >= 0 and 0 <= ts.nanosec < 1_000_000_000, '无效的采集时间')
    return ts.sec * 1_000_000_000 + ts.nanosec


def _pose(msg, frame):
    import numpy as np
    _require(msg.header.frame_id == frame, '机械臂反馈坐标系与标定不匹配')
    p, q = msg.pose.position, msg.pose.orientation
    quat = np.array([q.x, q.y, q.z, q.w], dtype=float)
    _require(abs(np.linalg.norm(quat) - 1) < 1e-4 and np.isfinite([p.x, p.y, p.z]).all(),
             '机械臂位置或四元数无效')
    return np.array([p.x, p.y, p.z]), quat / np.linalg.norm(quat)


def _matrix(p, q):
    import numpy as np
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w), p[0]],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w), p[1]],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y), p[2]],
                     [0., 0., 0., 1.]])


def _close(a, b, reason):
    import numpy as np
    angle = np.arccos(np.clip((np.trace(a[:3, :3].T @ b[:3, :3])-1)/2, -1, 1))
    _require(np.linalg.norm(a[:3, 3] - b[:3, 3]) <= .0002 and angle <= .002, reason)


def stationary_pose(cfg, before, after, stamps):
    import numpy as np
    for tool, offset in (before, after):
        _require(_stamp(tool) == _stamp(offset), '机械臂两路反馈不同步')
        _close(_matrix(*_pose(offset, 'Arm_Tip')), _transform(cfg['T_F_G']),
               '控制器 Abc 偏移与现场标定不一致')
    t0, t1 = _stamp(before[0]), _stamp(after[0])
    _require(0 < t1-t0 <= MAX_ARM_GAP and t0 <= min(stamps.values())
             and max(stamps.values()) <= t1 and max(stamps.values())-min(stamps.values()) <= MAX_SKEW,
             '图像和机械臂反馈时间不同步')
    p0, q0 = _pose(before[0], 'Base')
    p1, q1 = _pose(after[0], 'Base')
    _close(_matrix(p0, q0), _matrix(p1, q1), '拍摄期间机械臂位姿变化过大，请停稳后重试')
    # Normalized quaternion interpolation over a verified stationary interval.
    f = (stamps['color'] - t0)/(t1-t0)
    if q0 @ q1 < 0:
        q1 = -q1
    return _matrix(p0*(1-f)+p1*f, q0*(1-f)+q1*f)


def geometry(cfg, match):
    import numpy as np
    stamps = {key: _stamp(match[key]) for key in IMAGE}
    bg = stationary_pose(cfg, match['before'], match['after'], stamps)
    t0, t1 = _stamp(match['before'][0]), _stamp(match['after'][0])
    geo = {k: cfg[k] for k in ('frame', 'tool', 'R_taught', 'camera', 'stereo', 'engineering_axes',
                               'source_metadata', 'depth_settings')}
    reference, handeye = _handeye(cfg)
    # Controller feedback is Base <- Abc. Recover Base <- Arm_Tip only
    # when the supplied hand-eye matrix is referenced to the flange.
    if reference == 'T_F_C':
        base_reference = bg @ np.linalg.inv(_transform(cfg['T_F_G']))
    else:
        base_reference = bg
    geo.update(T_B_C=(base_reference @ handeye).tolist(),
               capture_state=dict(stamp_ns=stamps['color'], color_stamp_ns=stamps['color'],
                                  left_stamp_ns=stamps['left'], right_stamp_ns=stamps['right'],
                                  arm_before_ns=t0, arm_after_ns=t1, R_B_G=bg[:3, :3].tolist()),
               physical_accuracy_verified=False, offline_only=True)
    return geo


def _check_camera(cfg, key, img, info):
    import numpy as np
    if key == 'color':
        model = cfg['camera']['factory_rgb']
        expected = np.asarray(model['K'], dtype=float)
        shape = (1280, 720)
        frame = 'camera_color_optical_frame'
    else:
        model = cfg['stereo'][key]
        expected = np.array([[model['fx'], 0, model['cx']], [0, model['fy'], model['cy']], [0, 0, 1]])
        shape = (640, 480)
        frame = 'camera_infra1_optical_frame' if key == 'left' else 'camera_infra2_optical_frame'
    # The RealSense driver expresses the right projection in the left optical frame.
    allowed = (frame, 'camera_infra1_optical_frame') if key == 'right' else (frame,)
    _require(img.header.frame_id == frame and info.header.frame_id in allowed
             and _stamp(img) == _stamp(info) and (img.width, img.height) == shape
             and (info.width, info.height) == shape, f'{key} 光学坐标系、时间戳或图像尺寸不符')
    _require(np.allclose(np.asarray(info.k).reshape(3, 3), expected, atol=.01, rtol=0)
             and len(info.d) == 5 and np.allclose(info.d, model['coeffs'], atol=1e-5, rtol=0),
             f'{key} CameraInfo 与标定不匹配')
    if key == 'right':
        baseline = -float(info.p[3])/float(expected[0, 0])
        _require(abs(baseline - cfg['stereo']['baseline_m']) < .0001, '右红外投影与标定基线不一致')


def _mono(msg):
    import cv2
    import numpy as np
    _require(msg.encoding in ('mono8', '8UC1') and msg.step >= msg.width
             and len(msg.data) == msg.step*msg.height, '红外图必须为校正后的 Y8 灰度图')
    pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
    ok, encoded = cv2.imencode('.png', pixels)
    _require(ok, '红外图无损编码失败')
    return encoded.tobytes()


def encode(cfg, match):
    for key in IMAGE:
        _check_camera(cfg, key, match[key], match[key+'_info'])
    geo = geometry(cfg, match)
    return {'rgb.png': as_png(match['color']), 'left_ir.png': _mono(match['left']),
            'right_ir.png': _mono(match['right']),
            'geometry.json': json.dumps(geo, allow_nan=False).encode('utf8')}


def synchronize(queues):
    """Match fresh RGB/IR against their exact CameraInfos and bracketing pose pairs."""
    stamps = {key: set(queues[key]) & set(queues[key+'_info']) for key in IMAGE}
    arms = sorted(set(queues['tool']) & set(queues['offset']))
    if len(arms) < 2 or not all(stamps.values()):
        return None
    for t in sorted(stamps['color'], reverse=True):
        times = {k: min(ts, key=lambda x: abs(x-t)) for k, ts in stamps.items()}
        first, last = min(times.values()), max(times.values())
        if last-first > MAX_SKEW:
            continue
        for start, end in zip(arms, arms[1:]):
            if start <= first and end >= last and end-start <= MAX_ARM_GAP:
                match = {k+s: queues[k+s][stamp] for k, stamp in times.items() for s in ('', '_info')}
                for key, stamp in (('before', start), ('after', end)):
                    match[key] = (queues['tool'][stamp], queues['offset'][stamp])
                return match
    return None


def wrist_status(cache):
    """Report availability only. A click must still acquire and verify new samples."""
    capture = getattr(cache, 'pose_capture', None)
    if capture is None:
        issues = [getattr(cache, 'pose_unavailable', '') or '尚未配置腕部六维采集']
    else:
        try:
            issues = capture.issues()
        except RuntimeError:
            issues = ['暂时无法读取 ROS 设备状态，请检查连接']
    status = dict(ready=not issues, reason=issues[0] if issues else '', issues=issues)
    if isinstance(capture, Capture):
        status.update(capture.profile())
    else:
        status.update(factory='unconfigured', taught=dict(configured=False, ready=False,
                      source='', reason='请先加载现场配置'))
    return status


class Capture:
    """ROS callbacks collect bounded references only during an HTTP acquisition."""

    def __init__(self, node, cache, cfg, client, request):
        self.node, self.cache, self.cfg = node, cache, cfg
        self.client, self.request = client, request
        self.cv = threading.Condition()
        self.queues = None
        self.start = 0
        self.latest = {}
        self.factory = None
        self.factory_error = ''

    def profile(self):
        import taught_pose
        cfg = self.cfg
        reason = taught_pose.available(self)
        factory = 'fixed'
        if camera_binding.automatic(cfg):
            factory = 'matched' if self.factory else 'pending'
        return dict(factory=factory, taught=dict(
            configured=True, ready=not reason, reason=reason,
            revision=self.taught_revision(), source=cfg.get('taught_source', 'configured')))

    def taught_revision(self):
        return hashlib.sha256(json.dumps(self.cfg['R_taught']).encode()).hexdigest()

    def record(self, revision):
        import taught_pose
        if revision != self.taught_revision():
            raise ValueError('示教姿态已更新，请刷新后重试')
        rotation = taught_pose.record(self, CONFIG)
        self.cfg = dict(self.cfg, R_taught=rotation, taught_source='recorded')

    def probe_camera(self):
        try:
            binding = camera_binding.probe(self.cfg)
            _validate_parameters(dict(self.cfg, **binding))
            return binding
        except ValueError as exc:
            self.factory_error = str(exc)
            raise

    def bind_camera(self, binding):
        with self.cv:
            self.factory = binding
            self.factory_error = ''
            for key in (*IMAGE, *INFO):
                self.latest.pop(key, None)

    def live_config(self):
        if not camera_binding.automatic(self.cfg):
            return self.cfg
        if not self.factory:
            raise ValueError(self.factory_error or '请连接 D435i，自动核对出厂参数')
        return dict(self.cfg, **self.factory)


    def receive(self, key, msg):
        with self.cv:
            try:
                stamp = _stamp(msg)
            except ValueError:
                return
            if not 0 <= self.now() - stamp <= MAX_AGE:
                return
            # Idle monitoring retains timestamps only, never images or poses.
            self.latest[key] = stamp
            if self.queues is None or key not in self.queues or stamp <= self.start:
                return
            q = self.queues[key]
            q[stamp] = msg
            if len(q) > 6:
                del q[min(q)]
            self.cv.notify()

    def now(self):
        return self.node.get_clock().now().nanoseconds

    def _sources(self, *, arm_only=False):
        issues = []
        for device, name in (('camera', 'D435i 腕部相机'), ('arm', '机械臂')):
            if arm_only and device != 'arm':
                continue
            if not self.cache.devices.owned(device):
                issues.append(f'请通过「连接机器人」连接{name}')
        if issues:
            return [], issues
        arm = self.cache.state()['arm']
        if not arm['fresh']:
            issues.append('无有效机械臂实机反馈，请检查连接和故障状态')
        elif not arm['status'].startswith('mode=hardware moving=0 armed=0 fault=0 controller_busy=0 '):
            issues.append('请确认机械臂已停稳、控制器空闲且未使能运动')
        result = []
        for k, topic in (ARM if arm_only else TOPICS).items():
            source = self.node.get_publishers_info_by_topic(topic)
            expected = ('/', 'arm') if k in ARM else ('/camera', 'camera')
            if len(source) != 1 or (source[0].node_namespace, source[0].node_name) != expected:
                issues.append(f'{LABELS[k]}来源缺失或不唯一，请核对 {topic}')
                continue
            result.append(bytes(source[0].endpoint_gid))
        return result, issues

    def _publishers(self):
        result, issues = self._sources()
        if issues:
            raise ValueError(issues[0])
        return result

    def issues(self):
        """Inspect local driver state, ROS graph and stream freshness without a service call."""
        _, issues = self._sources()
        if camera_binding.automatic(self.cfg) and self.factory is None:
            issues.insert(0, self.factory_error or '请连接 D435i，自动核对出厂参数')
        if issues:
            return issues
        if not self.client.service_is_ready():
            issues.append('D435i 设备信息服务未就绪')
        with self.cv:
            now = self.now()
            missing = [LABELS[k] for k in TOPICS
                       if k not in self.latest or not 0 <= now - self.latest[k] <= MAX_AGE]
        if missing:
            issues.append('等待更新' + '、'.join(missing))
        return issues

    def _check_serial(self):
        _require(self.client.service_is_ready(), 'D435i 设备信息服务未就绪')
        done = threading.Event()
        future = self.client.call_async(self.request())
        future.add_done_callback(lambda _: done.set())
        if not done.wait(1.0):
            future.cancel()
            raise ValueError('读取 D435i 序列号超时')
        result = future.result()
        _require(result and result.serial_number == self.live_config()['camera']['serial'],
                 '腕部相机序列号与标定不一致')

    def capture(self):
        sources = self._publishers()
        binding = self.factory
        cfg = self.live_config()
        self._check_serial()
        with self.cv:
            _require(self.queues is None, '正在采集图像，请稍后重试')
            self.start = self.now()
            self.queues = {k: {} for k in TOPICS}
            deadline = time.monotonic() + 2
            try:
                while True:
                    match = synchronize(self.queues)
                    if match and 0 <= self.now() - _stamp(match['before'][0]) <= MAX_AGE:
                        break
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        missing = [LABELS[k] for k, q in self.queues.items() if not q]
                        detail = '缺少' + '、'.join(missing) if missing else '图像、相机参数与机械臂反馈未同步，请停稳后重试'
                        raise ValueError('六维采集超时，' + detail)
                    self.cv.wait(remaining)
            finally:
                self.queues = None
        _require(sources == self._publishers(), '采集期间设备来源发生变化')
        _require(binding is self.factory, '相机已重新连接，请重新采集')
        return encode(cfg, match)


def install(node, cache, sensor, image_type):
    """Keep ordinary RGB available even when no live 6D calibration is installed."""
    if cache.image_topic != IMAGE['color'] or node.get_parameter('use_sim_time').value:
        cache.pose_unavailable = '实机六维采集需要项目默认相机话题和真实时钟'
        return
    site = load_site(cache)
    if site is None:
        return
    try:
        cfg = _reference(site)
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import CameraInfo
        from realsense2_camera_msgs.srv import DeviceInfo
    except (ImportError, KeyError, OSError, TypeError, ValueError, OverflowError) as error:
        cache.pose_unavailable = '请核对六维标定文件及相机消息依赖'
        node.get_logger().warning(f'{cache.pose_unavailable} ({error})')
        return
    client = node.create_client(DeviceInfo, CAMERA + 'device_info')
    capture = Capture(node, cache, cfg, client, DeviceInfo.Request)

    def receiver(key):
        return lambda msg: capture.receive(key, msg)

    # The existing color callback supplies its original ROS message.
    for key, topic in TOPICS.items():
        if key != 'color':
            cls = PoseStamped if key in ARM else CameraInfo if key in INFO else image_type
            node.create_subscription(cls, topic, receiver(key), sensor)
    cache.pose_capture = capture
    if camera_binding.automatic(cfg):
        cache.devices.factory_capture = capture
    else:
        cache.devices.pose_serial = cfg['camera']['serial']
    cache.devices.targets['camera'] = 'D435i · 彩色与双目红外'
