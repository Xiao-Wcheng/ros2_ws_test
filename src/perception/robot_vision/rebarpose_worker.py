"""Studio pipe adapter for a locally verified RebarPose package. No hardware I/O."""
import base64
import hashlib
from io import BytesIO
import json
import math
import os
from pathlib import Path
import re
import sys
import tempfile
import time
import traceback


NATIVE = (1280, 720)
SIM = (640, 360)
STEREO = ('scene', 'ros6', 'sim6')
MAX_IMAGE = 12 * 1024**2
MAX_SCENE = 14 * 1024**2
SCENE_LIMITS = {'rgb.png': 6 * 1024**2, 'left_ir.png': 1024**2,
                'right_ir.png': 1024**2, 'geometry.json': 256 * 1024}
STAMP_KEYS = ('color_stamp_ns', 'left_stamp_ns', 'right_stamp_ns', 'arm_before_ns', 'arm_after_ns')
COMPONENTS = ('two_class', 'single_class', 'local_conv', 'foundationstereo')


class CudaFailed(RuntimeError):
    """Retry the complete frame once, including any earlier detector stages."""


def _components(raw):
    """Check the worker's private launch configuration, never per-frame parameters."""
    mapping = _json_dict(raw.encode())
    if not set(mapping).issubset(COMPONENTS):
        raise ValueError('未知的模型组件')
    result = {}
    for name, item in mapping.items():
        if (not isinstance(item, dict) or item.keys() != {'path', 'sha256'}
                or not isinstance(item['path'], str) or not isinstance(item['sha256'], str)
                or not re.fullmatch('[0-9a-f]{64}', item['sha256'])):
            raise ValueError('模型组件记录无效')
        path = Path(item['path'])
        if (not path.is_absolute() or path.name != item['sha256'] + '.onnx'
                or path.resolve() != path or not path.is_file()):
            raise ValueError('模型组件路径无效')
        result[name] = path, item['sha256']
    return result


class ModelSessions:
    """One verified set of sessions per worker. The installed package stays intact."""

    def __init__(self, module, runtime, components=None):
        self.module = module
        self.runtime = runtime
        self.components = components or {}
        self.sessions = {}
        self.cpu_load = module.load
        self.cuda = runtime.prepare_cuda(module.ort)
        self.reason = None
        if not self.cuda and 'CUDAExecutionProvider' in module.ort.get_available_providers():
            self.reason = 'CUDA 运行环境不可用'

    def load(self, name):
        if name not in self.sessions:
            self.sessions[name] = self._open_gpu(name) if self.cuda else self._open_cpu(name)
        return self.sessions[name]

    def _verified_path(self, name):
        if name in self.components:
            path, expected = self.components[name]
            if path.resolve() != path or not path.is_file():
                raise ValueError(f'{name} 模型组件路径无效')
        else:
            filename = name + '.onnx'
            path, expected = self.module.MODEL_DIR / filename, self.module.EXPECTED[filename]
        if self.module.digest(path) != expected:
            raise ValueError(f'{name} 模型校验失败，请核对权重文件')
        return path

    def _open_cpu(self, name):
        if name not in self.components:
            return self.cpu_load(name)
        # Mirror the package's CPU options for an overridden file. A CUDA
        # fallback must still use the operator's exact choice of components.
        path = self._verified_path(name)
        options = self.module.ort.SessionOptions()
        options.intra_op_num_threads = min(8 if name == 'foundationstereo' else 2,
                                           os.cpu_count() or 2)
        options.inter_op_num_threads = 1
        return self.module.ort.InferenceSession(str(path), sess_options=options,
                                                providers=['CPUExecutionProvider'])

    def _open_gpu(self, name):
        module = self.module
        path = self._verified_path(name)
        options = module.ort.SessionOptions()
        options.intra_op_num_threads = 2
        options.inter_op_num_threads = 1
        provider = self.runtime.cuda_provider()
        if name == 'foundationstereo':
            # cuDNN heuristic selection varied between launches on the RTX 5070 Ti.
            # Keep the stereo graph and convolution algorithm stable across runs.
            # The fixed cuDNN path reports the same fallback warning per Conv node
            # (over 1,200 lines). Keep ORT errors and the explicit device report.
            # These kernels use ORT's default logger, private to this worker.
            module.ort.set_default_logger_severity(3)
            options.use_deterministic_compute = True
            options.graph_optimization_level = module.ort.GraphOptimizationLevel.ORT_ENABLE_BASIC
            provider = (provider[0], dict(provider[1], cudnn_conv_algo_search='DEFAULT'))
        try:
            session = module.ort.InferenceSession(
                str(path), sess_options=options,
                providers=[provider, 'CPUExecutionProvider'])
            if 'CUDAExecutionProvider' not in session.get_providers():
                raise CudaFailed('CUDA 会话未启用')
            session.disable_fallback()
        except Exception as exc:
            raise CudaFailed('CUDA 模型加载失败') from exc
        return GpuSession(session)

    def prepare(self):
        """Open the same four sessions used by a stereo frame, without running models."""
        def load_all():
            start = time.monotonic()
            for name in COMPONENTS:
                self.load(name)
            return dict(action='prepare', elapsed_ms=round((time.monotonic() - start) * 1000, 2))

        return self._with_fallback(load_all)

    def process(self, pipeline, source, payload):
        return self._with_fallback(infer, pipeline, source, payload)

    def _with_fallback(self, operation, *args):
        start = time.monotonic()
        try:
            result = operation(*args)
        except CudaFailed as exc:
            traceback.print_exc()
            self.sessions.clear()
            self.cuda = False
            self.reason = str(exc)
        else:
            result['device'] = 'cuda' if self.cuda else 'cpu'
            if self.reason:
                result['fallback_reason'] = self.reason
            return result
        # Outside the exception block to release GPU buffers before the retry.
        retry_ms = round((time.monotonic() - start) * 1000, 2)
        result = operation(*args)
        result.setdefault('timings_ms', {})['retry_ms'] = retry_ms
        result.update(device='cpu', fallback_reason=self.reason,
                      elapsed_ms=round((time.monotonic() - start) * 1000, 2))
        return result


class GpuSession:
    def __init__(self, session):
        self.session = session

    def run(self, outputs, inputs):
        try:
            return self.session.run(outputs, inputs)
        except Exception as exc:
            raise CudaFailed('CUDA 推理失败') from exc


def _picture(payload, source):
    import numpy as np
    from PIL import Image, ImageOps

    try:
        with Image.open(BytesIO(payload), formats=('JPEG', 'PNG')) as original:
            if (original.width * original.height > NATIVE[0] * NATIVE[1]
                    or getattr(original, 'is_animated', False)):
                raise ValueError
            # A browser canvas may encode its opaque RGB surface as RGBA.
            if original.mode not in ('RGB', 'RGBA'):
                raise ValueError
            picture = ImageOps.exif_transpose(original).convert('RGB')
            mime = original.format.lower()
            if original.getexif().get(274, 1) != 1 or original.mode != 'RGB':
                buf = BytesIO()
                picture.save(buf, 'PNG')
                payload, mime = buf.getvalue(), 'png'
    except (OSError, SyntaxError, ValueError, Image.DecompressionBombError) as exc:
        raise ValueError('请提供 1280 × 720 单帧彩色 PNG 或 JPEG 原图') from exc

    resized = source == 'sim' and picture.size == SIM
    if resized:
        picture = picture.resize(NATIVE, getattr(Image, "Resampling", Image).BILINEAR)
    elif picture.size != NATIVE:
        w, h = picture.size
        raise ValueError(f'RebarPose 需要 1280 × 720 原图，当前为 {w} × {h}')
    return np.asarray(picture), payload, mime, resized


def _json_dict(raw):
    def unique(entries):
        result = dict(entries)
        if len(entries) != len(result):
            raise ValueError('输入包含重复字段')
        return result

    def finite(text):
        value = float(text)
        if not math.isfinite(value):
            raise ValueError('标定参数必须为有限数值')
        return value

    try:
        value = json.loads(raw.decode('utf-8-sig'), object_pairs_hook=unique,
                           parse_float=finite, parse_constant=finite)
    except (RecursionError, UnicodeError, json.JSONDecodeError) as exc:
        raise ValueError('双目数据或标定 JSON 格式错误') from exc
    if not isinstance(value, dict):
        raise ValueError('双目数据或标定必须是 JSON 对象')
    return value


def _decode_scene(payload, simulation=False):
    from PIL import Image

    if not 0 < len(payload) <= MAX_SCENE:
        raise ValueError('双目数据大小无效')
    data = _json_dict(payload)
    if data.keys() != SCENE_LIMITS.keys():
        raise ValueError('请选择同次采集的 rgb.png、left_ir.png、right_ir.png 和 geometry.json')
    files = {}
    for name, limit in SCENE_LIMITS.items():
        try:
            value = data[name]
            if not isinstance(value, str) or len(value) > 4 * ((limit + 2) // 3):
                raise ValueError
            raw = base64.b64decode(value, validate=True)
            if not 0 < len(raw) <= limit:
                raise ValueError
            if name.endswith('.png'):
                # Upstream uses the PNG axes as-is. Reject ambiguous orientation.
                expected = (NATIVE, 'RGB') if name == 'rgb.png' else ((640, 480), 'L')
                with Image.open(BytesIO(raw), formats=('PNG',)) as image:
                    if (image.size != expected[0] or image.getexif().get(274, 1) != 1
                            or getattr(image, 'is_animated', False)):
                        raise ValueError
                    # Browser canvases export opaque RGB(A) PNGs. Convert only
                    # simulator payloads to the upstream RGB / mono8 formats.
                    if simulation and image.mode in ('RGB', 'RGBA'):
                        if image.mode=='RGBA' and image.getextrema()[3] != (255, 255):
                            raise ValueError
                        raw = BytesIO()
                        image.convert(expected[1]).save(raw, format='PNG')
                        raw = raw.getvalue()
                    elif image.mode != expected[1]:
                        raise ValueError
            files[name] = raw
        except (ValueError, OSError, SyntaxError, Image.DecompressionBombError) as exc:
            raise ValueError(f'{name} 格式、尺寸、方向或大小不符，请使用相机原图及对应标定') from exc
    return files


def _transform_digest(transform):
    return hashlib.sha256(json.dumps(transform, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def _guards(directory):
    # A release contains only fingerprints; development can also use the
    # original, manifest-verified reference packs without copying them.
    index = directory / 'scene_guards.json'
    if index.is_file():
        records = json.loads(index.read_bytes())
        if (not isinstance(records, list) or len(records) != 2
                or any(set(row) != {*SCENE_LIMITS, 'T_B_C'} for row in records)):
            raise ValueError('参考场景校验清单无效')
        return records
    records = []
    for name in ('sample', 'sample_2'):
        folder = directory / name
        record = {key: hashlib.sha256((folder / key).read_bytes()).hexdigest() for key in SCENE_LIMITS}
        record['T_B_C'] = _transform_digest(_json_dict((folder / 'geometry.json').read_bytes())['T_B_C'])
        records.append(record)
    return records


def _validate_scene(directory, files, geo, source):
    import numpy as np

    if geo.get('frame', 'Base') != 'Base' or geo.get('tool', 'G') not in ('Abc', 'G'):
        raise ValueError('需提供机械臂 Base 下的工具 G 或 Abc 变换')
    state = geo['capture_state']
    live = source == 'ros6'
    if source == 'sim6' and (geo['camera'].get('serial') != 'STUDIO-SIM' or geo.get('tool') != 'G'):
        raise ValueError('仿真双目需要同一帧的虚拟相机参数')
    if live and (geo.get('frame') != 'Base' or geo.get('tool') != 'Abc'):
        raise ValueError('相机采集时要求机械臂为 Base 和 Abc')
    if live or any(k in state for k in STAMP_KEYS):
        stamps = [state.get(k) for k in STAMP_KEYS]
        if (not all(type(t) is int and t > 0 for t in stamps)
                or max(stamps[:3]) - min(stamps[:3]) > 12_000_000
                or not stamps[3] <= min(stamps[:3]) <= max(stamps[:3]) <= stamps[4]
                or not 0 < stamps[4] - stamps[3] <= 120_000_000):
            raise ValueError('相机与机械臂采集时间无效')
    for matrix, shape in [(geo['T_B_C'], (4, 4)), (geo['R_taught'], (3, 3)), (state['R_B_G'], (3, 3))]:
        a = np.asarray(matrix)
        if a.dtype.kind not in 'ifu' or a.shape != shape or not np.isfinite(a).all():
            raise ValueError('相机变换或示教姿态必须是有限数值矩阵')
    for key, dims in (('rgb', NATIVE), ('depth', (640, 480))):
        camera = geo['camera'][key]
        if (camera['width'], camera['height']) != dims:
            raise ValueError('相机标定分辨率与原图不符')
    known = _guards(directory)
    hashes = {name: hashlib.sha256(raw).hexdigest() for name, raw in files.items()}
    if not live and any(all(hashes[k] == row[k] for k in hashes) for row in known):
        return
    digest = _transform_digest(geo['T_B_C'])
    images = {v for k, v in hashes.items() if k.endswith('.png')}
    if (geo['camera'].get('serial') == 'DEMO-ONLY' or
            any(row['T_B_C'] == digest or row['geometry.json'] == hashes['geometry.json']
                or images.intersection(row[k] for k in hashes if k.endswith('.png')) for row in known)):
        raise ValueError('参考场景不可拆分或混用，请使用本次采集的三张原图、标定和拍照位姿')


def _scene(pipeline, source, payload):
    if not hasattr(pipeline, 'inputs') or not (pipeline.HERE / 'models/foundationstereo.onnx').is_file():
        raise ValueError('未安装完整的四模型 RebarPose 双目位姿包')
    files = _decode_scene(payload, simulation=source == 'sim6')
    try:
        geo = _json_dict(files['geometry.json'])
        _validate_scene(pipeline.HERE, files, geo, source)
        # The original offline reader validates rectification, camera intrinsics,
        # rigid transforms, reference rotations, depth thresholds and input hashes.
        with tempfile.TemporaryDirectory(prefix='studio-scene-') as temp:
            directory = Path(temp)
            for name, raw in files.items():
                (directory / name).write_bytes(raw)
            rgb, left, right, geo, hashes, _ = pipeline.inputs(directory)
    except (KeyError, TypeError, IndexError, OverflowError, OSError, AttributeError, RecursionError) as exc:
        raise ValueError('双目原图、几何参数或场景校验信息不完整') from exc
    return rgb, left, right, geo, hashes, files['rgb.png']


def _png(array):
    from PIL import Image
    data = BytesIO()
    Image.fromarray(array).save(data, format='PNG')
    return 'data:image/png;base64,' + base64.b64encode(data.getvalue()).decode('ascii')


def _depth_images(depth, settings):
    """Display/export only. Pose computation always uses original float colour-Z."""
    import numpy as np
    z = np.asarray(depth)
    if z.shape != NATIVE[::-1] or z.dtype.kind != 'f':
        raise ValueError('深度图与彩色图未配准')
    valid = np.isfinite(z) & (z > 0) & (z <= 65.535)
    if not valid.any():
        raise ValueError('未获得可用的配准深度')
    mm = np.zeros(z.shape, dtype=np.uint16)
    mm[valid] = np.clip(np.rint(z[valid].astype(np.float64) * 1000), 1, 65535).astype(np.uint16)
    low, high = settings.min_depth_m, settings.max_depth_m
    scale = np.clip((z[valid] - low) / (high - low), 0, 1)
    color = np.zeros((*z.shape, 3), dtype=np.uint8)
    # Black means no measurement, including occlusions and unprojected pixels.
    stops = np.linspace(0, 1, 5)
    palette = np.array([[229, 49, 40], [255, 190, 45], [58, 218, 134], [40, 181, 241], [35, 51, 196]])
    color[valid] = np.stack([np.interp(scale, stops, channel) for channel in palette.T], axis=1)
    return dict(depth_image=_png(color), depth_png=_png(mm), depth_range_mm=[low * 1000, high * 1000],
                depth_units='mm', depth_invalid=0, depth_frame='color_optical')


def _point(idx, item, scale, poses):
    center = item['joint_center']
    point = dict(point_id=idx, class_id=int(item['class_id']), score=float(item['confidence']),
                 box=[float(v) * scale for v in item['bbox']],
                 center=[float(center[k]) * scale for k in ('u', 'v')])
    if poses is not None:
        pose = poses.get(idx)
        if (item['id'] != idx or (item['decision'] == 'AVAILABLE') != (pose is not None)
                or (pose is not None and pose['id'] != idx)):
            raise ValueError('交点编号与位姿结果不匹配')
        point.update(decision=item['decision'], reasons=[str(r) for r in item['reasons']],
                     camera_xyz_mm=[float(v) * 1000 for v in pose['camera_xyz_m']] if pose else None,
                     base_tcp_mm=[float(v) * 1000 for v in pose['base_tcp_m']] if pose else None,
                     rpy_deg=[float(v) for v in pose['rpy_deg']] if pose else None,
                     rpy_rad=[math.radians(v) for v in pose['rpy_deg']] if pose else None,
                     R_B_G=pose['R_B_G'] if pose else None,
                     valid_depth_samples=int(pose['valid_depth_samples']) if pose else None)
    return point


def infer(pipeline, source, payload):
    start = time.monotonic()
    stereo = source in STEREO
    if stereo:
        rgb, left, right, geo, hashes, payload = _scene(pipeline, source, payload)
        mime, resized = 'png', False
    elif source in ('ros', 'file', 'sim'):
        rgb, payload, mime, resized = _picture(payload, source)
    else:
        raise ValueError('未知的 RebarPose 图像来源')

    # Include lazy session creation in each phase, decoding only in elapsed_ms.
    detect_start = time.monotonic()
    detections, _ = pipeline.detect(rgb)
    detect_end = time.monotonic()
    timings = dict(detect=round((detect_end - detect_start) * 1000, 2), stereo=0., geometry=0.)
    poses = None
    if stereo:
        disparity = pipeline.disparity(left, right)
        stereo_end = time.monotonic()
        timings['stereo'] = round((stereo_end - detect_end) * 1000, 2)
        cloud, depth = pipeline.geometry(rgb, disparity, geo, hashes)
        preview = _depth_images(depth, pipeline.DepthSettings(**geo['depth_settings']))
        # compute also records TIED / AVAILABLE / REJECTED and reasons on each detection.
        poses = pipeline.compute(detections, cloud, depth, geo)
        timings['geometry'] = round((time.monotonic() - stereo_end) * 1000, 2)

    width, height = SIM if resized else NATIVE
    points = [_point(i, d, width / NATIVE[0], poses) for i, d in enumerate(detections)]
    result = dict(width=width, height=height, sim_resized=resized, mode='stereo' if stereo else 'rgb',
                  elapsed_ms=round((time.monotonic() - start) * 1000, 2),
                  image=f'data:image/{mime};base64,' + base64.b64encode(payload).decode('ascii'),
                  detections=points, timings_ms=timings)
    if stereo:
        result.update(preview)
        result.update(available=len(poses), rejected=sum(p['decision'] == 'REJECTED' for p in points),
                      offline_only=True, physical_accuracy_verified=False,
                      frame='Base', tool=geo.get('tool', 'G'), input_sha256=hashes,
                      capture_stamps_ns={k: str(geo['capture_state'][k]) for k in STAMP_KEYS
                                         if k in geo['capture_state']},
                      rotation='R_B_G = Rz(yaw) @ Ry(pitch) @ Rx(roll)',
                      elapsed_ms=round((time.monotonic() - start) * 1000, 2))
    return result


def main():
    # Route library output to stderr before importing the package and ONNX Runtime.
    out = os.fdopen(os.dup(sys.stdout.fileno()), 'wb')
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())

    def send(obj):
        out.write(json.dumps(obj, allow_nan=False, separators=(',', ':')).encode() + b'\n')
        out.flush()

    try:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        from robot_vision import gpu_runtime
        sys.path.insert(0, str(Path(sys.argv[1]).resolve(strict=True)))
        import run as pipeline
        import inference
        # Only override the model loader inside this dedicated child. Geometry,
        # postprocessing and the original CPU loader are supplied by RebarPose.
        components = _components(os.environ.pop('G_ROBOT_COMPONENTS', '{}'))
        if 'foundationstereo' in components:
            # run.py imported MODEL_SHA by value and uses it for depth provenance.
            pipeline.MODEL_SHA = inference.MODEL_SHA = components['foundationstereo'][1]
        sessions = ModelSessions(inference, gpu_runtime, components)
        inference.load = sessions.load
    except Exception:
        traceback.print_exc()
        send({'error': 'RebarPose 初始化失败，请检查本地算法包和独立运行环境', 'status': 503})
        return

    stream = sys.stdin.buffer
    with pipeline.offline_guard():
        send(dict(info={}, providers=['cpu', 'cuda'] if sessions.cuda else ['cpu']))
        while line := stream.readline():
            try:
                params = json.loads(line)
                if params == {'action': 'prepare'}:
                    size = 0  # A complete line-only request with no image attached.
                else:
                    if not isinstance(params, dict) or 'action' in params:
                        raise ValueError
                    if params.get('source') not in ('ros', 'sim', 'file', *STEREO):
                        raise ValueError('图像来源无效')
                    size = params['size']
                    limit = MAX_SCENE if params['source'] in STEREO else MAX_IMAGE
                    if type(size) is not int or not 0 < size <= limit:
                        raise ValueError
            except (ValueError, KeyError, TypeError):
                send({'error': '推理请求格式或图像大小无效'})
                return
            payload = stream.read(size)
            if len(payload) != size:
                return
            try:
                send(sessions.prepare() if not size else sessions.process(pipeline, params['source'], payload))
            except ValueError as exc:
                send({'error': str(exc)[:240]})
            except Exception:
                traceback.print_exc()
                send({'error': 'RebarPose 推理失败，请检查模型、图像和标定参数'})


if __name__ == '__main__':
    main()
