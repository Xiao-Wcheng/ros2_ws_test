"""Inference-only model catalog and private ONNX worker. No ROS control APIs."""
import base64
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import threading
import time
from urllib.parse import parse_qsl

from component_store import Components, VisionError, check_name
from pose_capture import wrist_status

ROOT = Path(__file__).resolve().parents[2] / 'perception' / 'robot_vision'
# The exported tree owns its interpreter, inference package and new imports.
# A broken bundle must never silently select another user's installation.
BUNDLE = Path(__file__).resolve().parents[3] / 'runtime'
BUNDLED = BUNDLE.is_dir() or (BUNDLE.parent / 'DELIVERY.sha256').is_file()
DATA = BUNDLE if BUNDLED else Path.home() / '.local/share/G-Robot'
DEFAULT = DATA / 'vision-runtime' / ('Scripts/python.exe' if os.name == 'nt' else 'bin/python')
GPU_PYTHON = DATA / 'vision-runtime-gpu' / 'bin' / 'python'
MAX_MODEL = 200 * 1024**2
MAX_IMAGE = 12 * 1024**2
KEY = re.compile(r'[0-9a-f]{64}')
POSE_SOURCES = ('scene', 'ros6', 'sim6')
SOURCES = ('sim', 'file', 'ros') + POSE_SOURCES
MAX_SCENE = 14 * 1024**2
SCENE_PARTS = {'rgb.png': 6 * 1024**2, 'left_ir.png': 1024**2,
               'right_ir.png': 1024**2, 'geometry.json': 256 * 1024}


class RebarPose:
    """An administrator-installed pipeline, separate from user ONNX uploads."""

    def __init__(self, root):
        self.overrides = {}
        self.package = root / 'package'
        self.python = (GPU_PYTHON if root == BUNDLE / 'rebarpose'
                       else root / 'runtime' / 'bin' / 'python')
        self.key = (root / 'approved.sha256').read_text().strip()
        if not KEY.fullmatch(self.key):
            raise ValueError('Invalid RebarPose installation')
        self.info = dict(id=self.key, name='RebarPose · 钢筋交点', kind='rebarpose',
                         width=1280, height=720, names=['未绑扎交点', '已绑扎交点'],
                         mapping=['unbound', 'bound'], confirmed=True, device='auto')

    def verify(self):
        # A web upload can never install Python code. Verify this private copy
        # against the separately approved manifest before starting its worker.
        manifest = (self.package / 'SHA256SUMS').read_bytes()
        if hashlib.sha256(manifest).hexdigest() != self.key:
            raise VisionError('RebarPose 文件清单与安装版本不符', 503)
        files = {}
        for line in manifest.decode().splitlines():
            digest, name = line.split('  ', 1)
            path = self.package / name
            if (not KEY.fullmatch(digest) or path.resolve() != path
                    or not path.is_relative_to(self.package) or not path.is_file()):
                raise VisionError('RebarPose 安装不完整，请重新校验安装目录', 503)
            files[path] = digest
        if not self.python.is_file() or self.package / 'run.py' not in files:
            raise VisionError('RebarPose 运行环境缺失或安装目录发生变化', 503)
        for path in self.package.rglob('*'):
            if path.is_symlink() or (path.is_file() and path not in files and
                                     path != self.package / 'SHA256SUMS'):
                raise VisionError('RebarPose 安装目录含有未校验的文件', 503)
        for path, expected in files.items():
            digest = hashlib.sha256()
            with path.open('rb') as stream:
                for block in iter(lambda: stream.read(1024**2), b''):
                    digest.update(block)
            if digest.hexdigest() != expected:
                raise VisionError('RebarPose 文件校验失败，请重新安装经验证的算法包', 503)


class Session:
    """The bridge never imports the ONNX stack into the ROS Python environment."""

    def __init__(self, path, pipeline=None):
        override = os.environ.get('G_ROBOT_VISION_PYTHON')
        interpreter = override or (str(DEFAULT) if DEFAULT.is_file() else sys.executable)
        if BUNDLED and not override:
            if not GPU_PYTHON.is_file():
                raise VisionError('交付目录缺少推理解释器，请核对交付清单', 503)
            interpreter = str(GPU_PYTHON)
        self.prepared = False
        self.overrides = pipeline.overrides if isinstance(pipeline, RebarPose) else {}
        script = ROOT / 'worker.py'
        if pipeline:
            pipeline.verify()
            interpreter = str(pipeline.python)
            script = ROOT / 'rebarpose_worker.py'
        self.fallback = None
        if GPU_PYTHON.is_file() and (pipeline or not override):
            try:
                self._start(str(GPU_PYTHON), script, path)
                return
            except (OSError, VisionError) as exc:
                if isinstance(exc, VisionError) and exc.status != 503:
                    raise
                if interpreter == str(GPU_PYTHON):
                    # The single bundled ORT build also has a CPU provider.
                    # Retry initialization once without CUDA in this child only.
                    self.fallback = 'GPU 推理环境启动失败'
                    self._start(interpreter, script, path, cpu_only=True)
                    return
                self.fallback = 'GPU 推理环境启动失败'
        self._start(interpreter, script, path)

    def _start(self, interpreter, script, path, cpu_only=False):
        self.info = {}
        env = {**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '2'}
        env.pop('G_ROBOT_COMPONENTS', None)
        if self.overrides:
            env['G_ROBOT_COMPONENTS'] = json.dumps(self.overrides)
        if cpu_only:
            env['CUDA_VISIBLE_DEVICES'] = '-1'
        if interpreter == str(GPU_PYTHON):
            # cuDNN loads additional libraries at run time. Restrict these paths
            # to this child instead of changing the ROS process or login shell.
            libs = sorted(GPU_PYTHON.parents[1].glob('lib/python*/site-packages/nvidia/*/lib'))
            paths = [str(lib) for lib in libs] + [env.get('LD_LIBRARY_PATH', '')]
            env['LD_LIBRARY_PATH'] = os.pathsep.join(filter(None, paths))
        self.proc = subprocess.Popen(
            [interpreter, '-I', '-B', str(script), str(path)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env)
        try:
            hello = self.exchange()
            self.info, self.providers = hello['info'], hello['providers']
        except Exception:
            self.close()
            raise

    def exchange(self, image=None, model=None, source=None, *, prepare=False):
        # A CPU stereo pass alone can take longer than a minute.
        timeout = 300 if prepare or source in POSE_SOURCES else (90 if not self.info.get('device') else 20)
        timer = threading.Timer(timeout, self.proc.kill)
        timer.start()
        try:
            if prepare:
                self.proc.stdin.write(b'{"action":"prepare"}\n')
                self.proc.stdin.flush()
            elif image is not None:
                params = dict(size=len(image), source=source)
                if model.get('kind') != 'rebarpose':
                    params.update(conf=model['conf'], iou=model['iou'])
                self.proc.stdin.write(json.dumps(params).encode() + b'\n')
                self.proc.stdin.write(image)
                self.proc.stdin.flush()
            result = json.loads(self.proc.stdout.readline(64 * 1024**2))
            if 'error' in result:
                raise VisionError(result['error'], result.get('status', 400))
            if prepare and result.get('action') != 'prepare':
                raise VisionError('未收到预加载结果，请检查推理环境', 503)
            if prepare or image is not None:
                if result.get('device') not in ('cpu', 'cuda'):
                    raise VisionError('推理进程未返回实际设备', 503)
                if self.fallback and result['device'] == 'cpu':
                    result.setdefault('fallback_reason', self.fallback)
                if prepare or source in POSE_SOURCES:
                    self.prepared = True
                self.info = {**self.info, 'device': result['device'],
                             'fallback_reason': result.get('fallback_reason')}
            return result
        except (OSError, ValueError) as exc:
            self.close()
            raise VisionError('推理进程退出或超时，请检查模型和推理环境', 503) from exc
        finally:
            timer.cancel()

    def close(self):
        if self.proc.poll() is None:
            self.proc.kill()
        self.proc.wait()
        self.proc.stdin.close()
        self.proc.stdout.close()


def _settings(data, n):
    numbers = [data.get(k) for k in ('conf', 'iou')]
    labels = data.get('mapping')
    confirmed = data.get('confirmed')
    if (any(type(x) not in (int, float) or not 0 <= x <= 1 for x in numbers)
            or not isinstance(labels, list) or len(labels) != n
            or any(x not in ('unbound', 'bound', 'ignore', 'unknown') for x in labels)
            or type(confirmed) is not bool or data.get('target', 'auto') != 'auto'):
        raise VisionError('类别映射或阈值无效')
    return dict(conf=numbers[0], iou=numbers[1], mapping=labels, confirmed=confirmed)


def _frame(cache):
    # Use a new arrival and keep the exact immutable sample through inference.
    previous = cache.frame_sample()
    until = time.monotonic() + 1.5
    while time.monotonic() < until:
        item = cache.frame_sample()
        if item and (not previous or item['seq'] > previous['seq']):
            return item
        time.sleep(.015)
    raise VisionError('未收到新的腕部彩色帧，请检查 D435i 连接和图像话题', 503)


def _pose_frame(cache):
    """Only the server assembles a live scene. Browser payloads are always replay."""
    acquire = getattr(cache, 'capture_pose_scene', None)
    if not callable(acquire):
        raise VisionError('六维定位需要真机控制模式、相机和机械臂同步反馈', 503)
    try:
        files = acquire()
    except (ValueError, RuntimeError, TimeoutError) as exc:
        raise VisionError(str(exc), 503) from exc
    if (not isinstance(files, dict) or set(files) != set(SCENE_PARTS)
            or any(not isinstance(files[k], bytes) or not 0 < len(files[k]) <= limit
                   for k, limit in SCENE_PARTS.items())):
        raise VisionError('同步帧缺少三路原图或几何信息，请重新采集', 503)
    try:
        stamp = json.loads(files['geometry.json'])['capture_state']['stamp_ns']
        if type(stamp) is not int or stamp <= 0:
            raise ValueError
    except (ValueError, KeyError, TypeError) as exc:
        raise VisionError('缺少有效的采集时间，未计算位姿', 503) from exc
    packet = {k: base64.b64encode(raw).decode('ascii') for k, raw in files.items()}
    return json.dumps(packet, separators=(',', ':')).encode('ascii'), str(stamp)


class Vision:
    def __init__(self, idle_timeout_s=300):
        if not 0 < idle_timeout_s <= threading.TIMEOUT_MAX:
            raise ValueError('Invalid vision idle timeout')
        # Reject concurrent client operations, but let the first request wait
        # through timer bookkeeping or an idle worker's exit.
        self.lock = threading.Lock()
        self._lifetime_lock = threading.Lock()
        self.idle_timeout_s = idle_timeout_s
        self._deadline = 0.
        self._idle_timer = None
        self.path = Path(os.environ.get('G_ROBOT_MODELS') or DATA / 'models')
        self.catalog = self.path / 'studio.json'
        self.session = None
        self.models = {}
        self.active = None
        self.error = ''
        self.seq = 0
        self.components = None
        self.pipeline = None
        self.builtin = None
        # A custom model catalog is isolated unless its operator opts in.
        root = os.environ.get('G_ROBOT_REBARPOSE')
        if root is None and not os.environ.get('G_ROBOT_MODELS'):
            root = DATA / 'rebarpose'
        if root and (Path(root) / 'approved.sha256').is_file():
            try:
                self.pipeline = RebarPose(Path(root).resolve())
                self.builtin = self.active = self.pipeline.key
                if (self.pipeline.package / 'SHA256SUMS').is_file():
                    python = GPU_PYTHON if GPU_PYTHON.is_file() else self.pipeline.python
                    self.components = Components(self.path / 'components', self.pipeline, python,
                                                 ROOT / 'validate_component.py')
            except (OSError, ValueError, VisionError):
                self.error = 'RebarPose 安装记录或权重配置无效，请检查专用运行环境和 weights.json'
        elif BUNDLED and root == DATA / 'rebarpose':
            self.error = '交付目录缺少 RebarPose 安装记录，请核对交付清单'
        if self.catalog.exists():
            try:
                saved = json.loads(self.catalog.read_bytes())
                for item in saved['models']:
                    key = item['id']
                    if not KEY.fullmatch(key) or not self.file(key).is_file():
                        continue
                    _settings(item, len(item['names']))
                    self.models[key] = item
                if saved['active'] in self.models:
                    self.active = saved['active']
            except (OSError, ValueError, TypeError, KeyError, VisionError):
                self.error = '模型目录记录损坏，请检查 studio.json'

    def file(self, key):
        return self.path / (key + '.onnx')

    def view(self):
        builtins = [self.pipeline.info] if self.pipeline else []
        session = self.session
        if session and session.proc.poll() is not None:
            session = None
        current = session.info if session else {}
        models = []
        for item in builtins + list(self.models.values()):
            info = current if item['id'] == self.active else {}
            entry = dict(item, device=info.get('device', 'auto'))
            entry.pop('fallback_reason', None)
            if info.get('fallback_reason'):
                entry['fallback_reason'] = info['fallback_reason']
            models.append(entry)
        result = dict(active=self.active, models=models, loaded=session is not None,
                      idle_timeout_s=self.idle_timeout_s,
                      providers=session.providers if session else [])
        if self.components:
            result.update(self.components.snapshot,
                          prepared=bool(session and getattr(session, 'prepared', False) is True))
        if self.error:
            result['error'] = self.error
        return result

    def _arm_timer(self, delay):
        timer = threading.Timer(delay, self._expire)
        timer.daemon = True
        self._idle_timer = timer
        timer.start()

    def _used(self):
        # A single timer serves the whole worker, even during continuous detection.
        self._deadline = time.monotonic() + self.idle_timeout_s
        if self._idle_timer is None:
            self._arm_timer(self.idle_timeout_s)

    def _expire(self):
        # Inference, replacement and manual release hold this same lock.
        with self._lifetime_lock:
            if self._idle_timer is not threading.current_thread():
                return  # A previous worker was replaced while the timer waited.
            remaining = self._deadline - time.monotonic()
            if remaining > 0:
                self._arm_timer(remaining)
            else:
                self._release_session()

    def _release_session(self):
        if self._idle_timer is not None:
            self._idle_timer.cancel()
            self._idle_timer = None
        session, self.session = self.session, None
        if session is not None:
            session.close()

    def close(self):
        with self._lifetime_lock:
            self._release_session()

    def commit(self, models, active):
        self.path.mkdir(parents=True, exist_ok=True, mode=0o700)
        meta = dict(active=active, models=list(models.values()))
        with tempfile.NamedTemporaryFile(dir=self.path, delete=False) as f:
            temp = Path(f.name)
            f.write(json.dumps(meta, allow_nan=False).encode())
        try:
            os.replace(temp, self.catalog)
        finally:
            temp.unlink(missing_ok=True)
        self.models, self.active = models, active

    def activate(self, key, name=None, temp=None):
        if self.pipeline and key == self.builtin:
            if temp is not None:
                raise VisionError('内置算法不能被单个文件替换')
            candidate = Session(self.pipeline.package, self.pipeline)
            try:
                if self.active != key:
                    self.commit(self.models, key)
            except Exception:
                candidate.close()
                raise
            self._release_session()
            self.session = candidate
            self._used()
            return self.view()
        dest = self.file(key)
        if temp is None:
            if not dest.is_file() or dest.is_symlink() or dest.stat().st_size > MAX_MODEL:
                raise VisionError('找不到该模型，请重新导入')
            if hashlib.sha256(dest.read_bytes()).hexdigest() != key:
                raise VisionError('模型内容已变化，请重新导入')
        # Keep the previous session usable until the replacement passes warm-up.
        candidate = Session(temp or dest)
        try:
            item = self.models.get(key)
            if not item:
                item = dict(id=key, name=name, conf=.5, iou=.45, target='auto',
                            mapping=['unknown'] * len(candidate.info['names']), confirmed=False)
            elif item['names'] != candidate.info['names']:
                raise VisionError('类别发生变化，请删除旧记录后重新导入')
            if temp is not None:
                os.replace(temp, dest)
            metadata = {**item, **candidate.info}
            # The loaded process owns device state. A saved catalog can outlive it.
            metadata.pop('device', None)
            metadata.pop('fallback_reason', None)
            self.commit({**self.models, key: metadata}, key)
        except Exception:
            candidate.close()
            if temp is not None and key not in self.models:
                dest.unlink(missing_ok=True)
            raise
        self._release_session()
        self.session = candidate
        self._used()
        return self.view()

    def upload(self, name, source, size):
        check_name(name)
        self.path.mkdir(parents=True, exist_ok=True, mode=0o700)
        digest = hashlib.sha256()
        with tempfile.TemporaryDirectory(dir=self.path) as folder:
            temp = Path(folder) / 'detect.onnx'
            with temp.open('wb') as out:
                while size:
                    part = source.read(min(size, 1024**2))
                    if not part:
                        raise VisionError('上传中断，原模型保持不变')
                    out.write(part)
                    digest.update(part)
                    size -= len(part)
            return self.activate(digest.hexdigest(), name, temp)

    def model(self, data):
        if not isinstance(data, dict) or not isinstance(data.get('id'), str) or not KEY.fullmatch(data['id']):
            raise VisionError('无效模型编号')
        action, key = data.get('action'), data['id']
        if action == 'prepare':
            if key != self.builtin or key != self.active or not self.components:
                raise VisionError('请先启用 RebarPose', 409)
            self.components.check_revision(data.get('revision'))
            if not self.session or self.session.proc.poll() is not None:
                self.activate(key)
            try:
                self.session.exchange(prepare=True)
            except Exception:
                self._release_session()
                raise
            self._used()
            return self.view()
        if action == 'release':
            if key != self.active:
                raise VisionError('当前模型已切换，请刷新', 409)
            self._release_session()
            return self.view()
        if key == self.builtin:
            if action == 'activate':
                return self.activate(key)
            raise VisionError('请在 RebarPose 组件列表中单独更换权重')
        if key not in self.models:
            raise VisionError('该模型已不存在，请刷新', 409)
        if action == 'activate':
            return self.activate(key)
        if action == 'delete':
            active = self.active == key
            self.commit({k: v for k, v in self.models.items() if k != key},
                        self.builtin if active else self.active)
            if active:
                self._release_session()
            self.file(key).unlink(missing_ok=True)
        elif action == 'configure':
            if key != self.active:
                raise VisionError('当前模型已切换，请刷新', 409)
            item = self.models[key]
            cfg = _settings(data, len(item['names']))
            self.commit({**self.models, key: {**item, **cfg}}, key)
        else:
            raise VisionError('未知模型操作')
        return self.view()

    def detect(self, key, source, image, cache):
        if not self.active or key != self.active:
            raise VisionError('模型未加载或已切换，请刷新', 409)
        started = time.perf_counter()
        builtin = key == self.builtin
        if source not in SOURCES:
            raise VisionError('图像来源无效')
        if source in POSE_SOURCES and not builtin:
            raise VisionError('六维定位需要完整的 RebarPose 四模型组件')
        capture_stamp = None
        if source == 'ros6':
            image, capture_stamp = _pose_frame(cache)
        frame = _frame(cache) if source == 'ros' else None
        if frame:
            if builtin:
                from telemetry import as_png
                if frame.get('raw') is None:
                    raise VisionError('未收到腕部相机原始彩色图，请检查图像话题', 503)
                if (frame.get('width'), frame.get('height')) != (1280, 720):
                    raise VisionError('RebarPose 需要 D435i 输出 1280 × 720 彩色图')
                image = as_png(frame['raw'])
            else:
                image = frame['jpeg']
        startup_ms = 0.
        if not self.session or self.session.proc.poll() is not None:
            before_load = time.perf_counter()
            self.activate(key)
            startup_ms = (time.perf_counter() - before_load) * 1000
        item = self.pipeline.info if builtin else self.models[key]
        try:
            result = self.session.exchange(image, item, source)
        finally:
            # Start the idle interval after the worker finishes, never at request
            # arrival. Polling, showing results or exporting does not extend it.
            if self.session.proc.poll() is None:
                self._used()
            else:
                self._release_session()
        if source in POSE_SOURCES:
            if (result.get('mode') != 'stereo' or result.get('frame') != 'Base'
                    or not result.get('depth_png') or not result.get('depth_image')):
                raise VisionError('未返回完整的深度与位姿结果，已丢弃本次识别', 503)
            # A capture is an observation, never a motion command or an interlock.
            result.update(physical_accuracy_verified=False, offline_only=True)
        for box in result['detections']:
            i = box['class_id']
            box.update(label=item['names'][i], state=item['mapping'][i] if item['confirmed'] else 'unknown')
        self.seq += 1
        result.update(id=key, source=source, seq=frame['seq'] if frame else self.seq,
                      stamp_ns=frame.get('stamp_ns') if frame else capture_stamp)
        if builtin:
            if self.components:
                result['revision'] = self.components.snapshot['revision']
            result.setdefault('timings_ms', {}).update(
                startup=round(startup_ms, 2), total=round((time.perf_counter() - started) * 1000, 2))
        else:
            result.update(conf=item['conf'], iou=item['iou'])
        return result

    def _status(self, cache):
        status = self.view()
        status['wrist'] = wrist_status(cache)
        handeye = getattr(cache, 'handeye', None)
        if handeye:
            ready = cache.pose_capture is not None
            status = dict(status, handeye=dict(handeye, ready=ready,
                          reason='' if ready else cache.pose_unavailable))
        return status

    def handle(self, method, url, headers, stream, cache):
        # Reopening the workspace during inference should still list models.
        if method == 'GET' and url == '/api/vision':
            return self._status(cache)
        if not self.lock.acquire(blocking=False):
            raise VisionError('视觉中心正在处理另一项请求，请稍后重试', 409)
        try:
            if method != 'POST':
                raise VisionError('未知接口', 404)
            with self._lifetime_lock:
                return self._post(url, headers, stream, cache)
        finally:
            self.lock.release()

    def _post(self, url, headers, stream, cache):
        if self.error:
            raise VisionError(self.error, 503)
        route, _, query = url.partition('?')
        args = parse_qsl(query, keep_blank_values=True, max_num_fields=3,
                         strict_parsing=True) if query else []
        params = dict(args)
        size = int(headers.get('Content-Length', '0'))
        mime = headers.get_content_type()
        if ('Transfer-Encoding' in headers or len(args) != len(params)
                or len(headers.get_all('Content-Length', [])) > 1):
            raise VisionError('请求格式无效')
        if route == '/api/vision/taught' and not query:
            if mime != 'application/json' or not 0 < size <= 256:
                raise VisionError('记录姿态请求格式无效')
            raw = stream.read(size)
            if len(raw) != size:
                raise VisionError('记录姿态请求不完整')
            data = json.loads(raw)
            if (not isinstance(data, dict) or data.get('action') != 'record'
                    or set(data) != {'action', 'revision'}
                    or not isinstance(data['revision'], str) or not KEY.fullmatch(data['revision'])):
                raise VisionError('只能记录机械臂当前的实测姿态')
            capture = getattr(cache, 'pose_capture', None)
            if capture is None or not self.builtin or self.active != self.builtin:
                raise VisionError('请在真机视觉中心连接机械臂并加载现场配置', 409)
            try:
                capture.record(data['revision'])
            except ValueError as exc:
                raise VisionError(str(exc), 409) from exc
            return self._status(cache)
        if route == '/api/vision/component':
            if not self.components:
                raise VisionError('未安装完整的 RebarPose 算法包', 409)
            if mime == 'application/octet-stream' and set(params) == {'key', 'revision', 'name'}:
                changed = self.components.change(**params, source=stream, size=size)
            elif not query and mime == 'application/json' and 0 < size <= 65536:
                data = json.loads(stream.read(size))
                if (not isinstance(data, dict) or set(data) != {'key', 'revision', 'action'}
                        or data['action'] != 'reset'):
                    raise VisionError('恢复参数格式无效')
                changed = self.components.change(data['key'], data['revision'])
            else:
                raise VisionError('组件上传参数无效')
            if changed and self.active == self.builtin:
                self._release_session()
            return self.view()
        if route == '/api/vision/import' and set(params) == {'name'}:
            if not 0 < size <= MAX_MODEL or mime != 'application/octet-stream':
                raise VisionError('模型应为小于等于 200 MiB 的 ONNX 文件')
            return self.upload(params['name'], stream, size)
        if route == '/api/vision/model' and not query:
            if not 0 < size <= 65536 or mime != 'application/json':
                raise VisionError('模型参数格式无效')
            return self.model(json.loads(stream.read(size)))
        if route == '/api/vision/detect' and set(params) in (
                {'source', 'id'}, {'source', 'id', 'revision'}):
            if (params['id'] == self.builtin and self.components
                    and ('revision' in params or self.components.selected)):
                self.components.check_revision(params.get('revision'))
            src = params['source']
            if src in ('scene', 'sim6') and mime == 'application/json' and 0 < size <= MAX_SCENE:
                payload = stream.read(size)
                if len(payload) == size:
                    return self.detect(params['id'], src, payload, cache)
            if src in ('ros', 'ros6') and size == 0:
                return self.detect(params['id'], src, None, cache)
            if (src in ('sim', 'file') and 0 < size <= MAX_IMAGE
                    and mime in ('image/png', 'image/jpeg')):
                image = stream.read(size)
                if len(image) == size:
                    return self.detect(params['id'], src, image, cache)
            raise VisionError('请检查图像来源、格式与大小')
        raise VisionError('未知接口', 404)
