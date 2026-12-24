"""YOLOv8/11 Detect ONNX adapter. RGB input, xywh pixels and per-class scores."""
import ast
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image


_MAX_CLASSES = 1024
_MAX_ROWS = 131072
_MAX_OUTPUT = 32 * 1024 * 1024
_MAX_ELEMENTS = 128 * 1024 * 1024


def providers():
    """Return providers compiled into this runtime. Session creation verifies CUDA."""
    try:
        import onnxruntime as ort
    except ImportError:
        return []
    available = ort.get_available_providers()
    return [name for name, provider in [('cpu', 'CPUExecutionProvider'),
                                        ('cuda', 'CUDAExecutionProvider')]
            if provider in available]


def _literal(text):
    if len(text) > 65536:
        raise ValueError('模型元数据过长')
    try:
        return json.loads(text)
    except ValueError:
        try:
            # Ultralytics also writes Python dictionaries with numeric keys.
            return ast.literal_eval(text)
        except (SyntaxError, TypeError, ValueError, RecursionError) as exc:
            raise ValueError('模型元数据格式无效') from exc


def _metadata(props):
    if props.get('task', 'detect').strip().lower() != 'detect':
        raise ValueError('仅支持 YOLOv8/11 Detect 目标检测模型')
    args = _literal(props.get('args', '{}'))
    if not isinstance(args, dict):
        raise ValueError('模型导出参数格式无效')
    for meta in (props, args):
        for key in ('nms', 'end2end'):
            if str(meta.get(key)).lower() not in ('false', 'none', '0'):
                raise ValueError('请导出未内置 NMS 的原始 YOLO 检测输出')
    if 'names' not in props:
        return {'names': []}
    names = _literal(props['names'])
    if isinstance(names, dict):
        names = [names.get(i, names.get(str(i))) for i in range(len(names))]
    if (not isinstance(names, list) or not 1 <= len(names) <= _MAX_CLASSES
            or any(not isinstance(s, str) or not s.strip() or len(s) > 128 for s in names)):
        raise ValueError('类别名称无效，类别编号须从 0 连续排列')
    return {'names': [name.strip() for name in names]}


def _layout(shape, names, width, height):
    """Return index of the feature axis and the labels in class-ID order."""
    if (len(shape) != 3 or shape[0] != 1 or min(shape) < 1
            or math.prod(shape) > _MAX_OUTPUT):
        raise ValueError('需要单批次的三维检测输出')
    # Plain exports without class metadata must match the standard 3-scale head.
    expected = sum((width // s) * (height // s) for s in (8, 16, 32))
    axes = []
    for axis in (1, 2):
        classes, rows = shape[axis] - 4, shape[3-axis]
        if not (1 <= classes <= _MAX_CLASSES and rows <= _MAX_ROWS):
            continue
        if names and classes != len(names):
            continue
        if not names and rows != expected:
            continue
        if axis == 2 and classes == 2 and rows in (100, 300, 1000) and rows != expected:
            # Common post-NMS outputs encode xyxy, confidence, class ID.
            continue
        axes.append(axis)
    if len(axes) != 1:
        raise ValueError('无法确定检测输出，需 [1,4+类别数,N] 或转置格式，请保留 names 并关闭 NMS')
    axis = axes[0]
    return axis, names or [f'class_{i}' for i in range(shape[axis] - 4)]


def _input_size(shape):
    if (len(shape) != 4 or shape[1] != 3
            or (isinstance(shape[0], int) and shape[0] != 1)):
        raise ValueError('需要单张 RGB 图像，输入形状为 [1,3,H,W]')
    height, width = [d if isinstance(d, int) else 640 for d in shape[2:]]
    if not (0 < width <= 2048 and 0 < height <= 2048):
        raise ValueError('输入宽高须在 1 至 2048 像素之间')
    return width, height


def _size_guard(dims):
    sizes = list(dims)
    if (len(sizes) > 16 or any(d < 0 for d in sizes)
            or math.prod(max(1, d) for d in sizes) > _MAX_ELEMENTS):
        raise ValueError('模型张量尺寸超出限制')


def _check_graph(graph, onnx, depth=0):
    if depth > 12 or graph.sparse_initializer:
        raise ValueError('不支持嵌套过深的图或稀疏权重')
    for item in [*graph.input, *graph.output, *graph.value_info]:
        dims = item.type.tensor_type.shape.dim
        _size_guard(d.dim_value for d in dims if d.HasField('dim_value'))
    tensors = list(graph.initializer)
    for node in graph.node:
        if node.domain not in ('', 'ai.onnx'):
            raise ValueError('不支持自定义算子域')
        if node.op_type == 'NonMaxSuppression':
            raise ValueError('请使用未内置 NMS 的模型')
        for attr in node.attribute:
            if attr.HasField('sparse_tensor') or attr.sparse_tensors:
                raise ValueError('不支持稀疏权重')
            if attr.HasField('t'):
                tensors.append(attr.t)
            tensors.extend(attr.tensors)
            if attr.HasField('g'):
                _check_graph(attr.g, onnx, depth + 1)
            for child in attr.graphs:
                _check_graph(child, onnx, depth + 1)
    for tensor in tensors:
        if tensor.external_data or tensor.data_location == onnx.TensorProto.EXTERNAL:
            raise ValueError('请导出单个 ONNX 文件，不支持外部权重')
        _size_guard(tensor.dims)


def _session(ort, data, device, cuda):
    """Try CUDA once in auto mode, including ORT's silent CPU fallback."""
    options = ort.SessionOptions()
    options.intra_op_num_threads = 2
    options.inter_op_num_threads = 1
    cpu = ['CPUExecutionProvider']
    reason = None
    if device != 'cpu' and cuda:
        from .gpu_runtime import cuda_provider, prepare_cuda
        reason = 'CUDA 运行库不可用'
        try:
            if prepare_cuda(ort):
                reason = 'CUDA 会话初始化失败'
                session = ort.InferenceSession(data, sess_options=options,
                                               providers=[cuda_provider(), *cpu])
                if 'CUDAExecutionProvider' in session.get_providers():
                    return session, None
                # ORT may construct a CPU-only session even when CUDA was requested.
                if device == 'auto' and session.get_providers() == cpu:
                    return session, reason
        except Exception as exc:
            if device == 'cuda':
                raise ValueError(reason) from exc
        if device == 'cuda':
            raise ValueError(reason)
    try:
        return ort.InferenceSession(data, sess_options=options, providers=cpu), reason
    except Exception as exc:
        raise ValueError('ONNX Runtime 无法加载模型，请核对算子、模型版本与推理设备') from exc


def _open(path, device):
    try:
        import onnx
        import onnxruntime as ort
    except ImportError as exc:
        raise ValueError('视觉运行环境缺少 ONNX 或 ONNX Runtime') from exc
    if device not in ('auto', 'cpu', 'cuda'):
        raise ValueError('未知推理设备')
    cuda = 'cuda' in providers()
    if device == 'cuda' and not cuda:
        raise ValueError('当前运行环境不支持 CUDA')
    data = Path(path).read_bytes()
    # Never resolve external files. Hand ORT the same bytes we checked.
    try:
        model = onnx.load_model_from_string(data)
    except Exception as exc:
        raise ValueError('无法解析 ONNX 文件') from exc
    if model.functions or model.training_info:
        raise ValueError('不支持自定义函数或训练图')
    graph = model.graph
    if len(graph.input) != 1 or len(graph.output) != 1:
        raise ValueError('模型必须只有一个图像输入和一个检测输出')
    _check_graph(graph, onnx)
    meta = _metadata({x.key: x.value for x in model.metadata_props})
    x, y = (value.type.tensor_type for value in (graph.input[0], graph.output[0]))
    if x.elem_type != onnx.TensorProto.FLOAT or y.elem_type != onnx.TensorProto.FLOAT:
        raise ValueError('仅支持 float32 输入与输出')
    size = _input_size([d.dim_value if d.HasField('dim_value') else None for d in x.shape.dim])
    if len(y.shape.dim) != 3:
        raise ValueError('输出形状须为三维')
    if any(d.HasField('dim_value') and d.dim_value > _MAX_ROWS for d in y.shape.dim):
        raise ValueError('模型输出维度超出限制')
    if all(d.HasField('dim_value') for d in y.shape.dim):
        _layout(tuple(d.dim_value for d in y.shape.dim), meta['names'], *size)
    del model, graph, x, y
    session, reason = _session(ort, data, device, cuda)
    if reason:
        meta['fallback_reason'] = reason
    session.disable_fallback()
    return session, meta


def _letterbox(image, width, height):
    h, w, _ = image.shape
    gain = min(width / w, height / h)
    rw, rh = max(1, round(w * gain)), max(1, round(h * gain))
    left, top = (width - rw) // 2, (height - rh) // 2
    buf = np.full((height, width, 3), 114, dtype=np.uint8)
    buf[top:top+rh, left:left+rw] = Image.fromarray(image).resize(
        (rw, rh), getattr(Image, 'Resampling', Image).BILINEAR)
    tensor = np.ascontiguousarray(buf.transpose(2, 0, 1)[None], dtype=np.float32)
    tensor /= 255.0
    return tensor, (left, top, rw / w, rh / h)


def _nms(boxes, classes, scores, iou):
    order = np.argsort(-scores, kind='stable')[:3000]
    areas = np.prod(boxes[:, 2:] - boxes[:, :2], axis=1)
    for _ in range(300):
        if not order.size:
            break
        current, order = order[0], order[1:]
        yield current
        lo = np.maximum(boxes[order, :2], boxes[current, :2])
        hi = np.minimum(boxes[order, 2:], boxes[current, 2:])
        overlap = np.prod(np.maximum(hi - lo, 0), axis=1)
        union = areas[order] + areas[current] - overlap
        order = order[(classes[current] != classes[order]) | (overlap <= iou * union)]


class Detector:
    """Single-image detector with a cached inference session and startup probe."""

    def __init__(self, path, device='auto'):
        session, meta = _open(path, device)
        self._session = session
        self._auto = device == 'auto'
        self._input_name = session.get_inputs()[0].name
        self.width, self.height = _input_size(session.get_inputs()[0].shape)
        backend = 'cuda' if 'CUDAExecutionProvider' in session.get_providers() else 'cpu'
        if device == 'cuda' and backend != 'cuda':
            raise ValueError('CUDA 初始化失败，请检查驱动和运行库')
        self.info = dict(meta, device=backend, width=self.width, height=self.height)
        probe = self._run(np.zeros((1, 3, self.height, self.width), np.float32))
        self._axis, names = _layout(probe.shape, meta['names'], self.width, self.height)
        rows = probe[0].T if self._axis == 1 else probe[0]
        finite = np.isfinite(rows).all(axis=1)
        if not finite.any() or np.any((rows[finite, 4:] < 0) | (rows[finite, 4:] > 1)):
            raise ValueError('模型未输出有效的类别概率')
        self.info['names'] = names

    def _run(self, tensor):
        feed = {self._input_name: tensor}
        try:
            return self._session.run(None, feed)[0]
        except Exception as exc:
            if not self._auto or self.info['device'] != 'cuda':
                raise ValueError('模型推理失败，请检查模型尺寸、算子和推理设备') from exc
        # Rebuild from the same validated bytes, retry this frame once, then
        # keep the CPU session for subsequent frames until the next activation.
        try:
            self._session.set_providers(['CPUExecutionProvider'])
            if self._session.get_providers() != ['CPUExecutionProvider']:
                raise RuntimeError('CPU execution provider unavailable')
            self.info.update(device='cpu', fallback_reason='CUDA 推理失败')
            return self._session.run(None, feed)[0]
        except Exception as exc:
            raise ValueError('CUDA 与 CPU 推理均失败，请检查模型和运行环境') from exc

    def detect(self, rgb, conf, iou):
        if (not isinstance(rgb, np.ndarray) or rgb.dtype != np.uint8 or rgb.ndim != 3
                or rgb.shape[2] != 3 or min(rgb.shape) < 1):
            raise ValueError('需要 RGB uint8 图像')
        if not 0 <= conf <= 1 or not 0 <= iou <= 1:
            raise ValueError('置信度和 IoU 必须在 0 到 1 之间')
        tensor, (left, top, sx, sy) = _letterbox(rgb, self.width, self.height)
        output = self._run(tensor)
        axis, _ = _layout(output.shape, self.info['names'], self.width, self.height)
        if axis != self._axis:
            raise ValueError('检测输出格式与预热结果不一致')
        rows = output[0].T if axis == 1 else output[0]
        rows = rows[np.isfinite(rows).all(axis=1)]
        classes = rows[:, 4:].argmax(axis=1)
        scores = rows[np.arange(len(rows)), 4 + classes]
        keep = ((scores >= conf) & (scores > 0) & (scores <= 1)
                & (rows[:, 4:] >= 0).all(axis=1) & (rows[:, 2:4] > 0).all(axis=1))
        xywh = rows[keep, :4].astype(np.float64)
        half = xywh[:, 2:] / 2
        boxes = np.column_stack((xywh[:, :2] - half, xywh[:, :2] + half))
        boxes -= [left, top, left, top]
        boxes /= [sx, sy, sx, sy]
        h, w = rgb.shape[:2]
        np.clip(boxes, 0, [w, h, w, h], out=boxes)
        valid = (boxes[:, 2:] > boxes[:, :2]).all(axis=1)
        boxes, classes, scores = boxes[valid], classes[keep][valid], scores[keep][valid]
        centers = (boxes[:, :2] + boxes[:, 2:]) / 2
        return [{'class_id': int(classes[i]), 'score': float(scores[i]),
                 'box': boxes[i].tolist(), 'center': centers[i].tolist()}
                for i in _nms(boxes, classes, scores, iou)]
