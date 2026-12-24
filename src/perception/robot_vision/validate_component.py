"""Validate one staged RebarPose ONNX against its installed counterpart on CPU."""
import json
import os
from pathlib import Path
import sys


KEYS = ('two_class', 'single_class', 'local_conv', 'foundationstereo')


class InvalidComponent(ValueError):
    """Safe, user-facing validation error."""


def _signature(path, onnx):
    from robot_vision.detector import _check_graph

    try:
        model = onnx.load_model(path, format='protobuf', load_external_data=False)
    except Exception:
        raise InvalidComponent('无法解析 ONNX，请检查文件格式与完整性') from None
    if model.functions or model.training_info or any(
            ops.domain not in ('', 'ai.onnx') for ops in model.opset_import):
        raise InvalidComponent('不支持自定义算子、函数或训练图')
    graph = model.graph
    try:
        # Includes tensors in attributes, nested graphs and initializers.
        _check_graph(graph, onnx)
    except ValueError as exc:
        raise InvalidComponent(str(exc)) from None
    if not graph.input or not graph.output:
        raise InvalidComponent('模型缺少输入或输出')
    # Symbol names may change on export. Preserve the equality constraints
    # between the batch axes of rgb, valid and logits, regardless of I/O order.
    symbols = {}
    signature = {}
    for role, values in (('输入', graph.input), ('输出', graph.output)):
        for value in sorted(values, key=lambda v: v.name):
            tensor = value.type.tensor_type
            if tensor.elem_type != onnx.TensorProto.FLOAT:
                raise InvalidComponent(f'{role}必须是 float32 张量')
            if not value.name or (role, value.name) in signature or not tensor.HasField('shape'):
                raise InvalidComponent(f'请检查模型{role}名称和形状')
            shape = []
            for d in tensor.shape.dim:
                if d.dim_param:
                    shape.append(symbols.setdefault(d.dim_param, f'N{len(symbols)}'))
                elif d.dim_value > 0:
                    shape.append(d.dim_value)
                else:
                    raise InvalidComponent(f'{role}维度无效，动态批次维须有名称')
            signature[role, value.name] = tuple(shape)
    return signature


def validate(key, candidate, builtin):
    if key not in KEYS or builtin.name != key + '.onnx':
        raise InvalidComponent('请指定正确的 RebarPose 组件')
    import onnx
    import onnxruntime as ort

    # Keep only the small signature. In particular, do not retain a 1.58 GB
    # stereo protobuf while loading the next file or constructing a session.
    expected = _signature(builtin, onnx)
    actual = _signature(candidate, onnx)
    if actual.keys() != expected.keys():
        names = '、'.join(role + ' ' + name for role, name in expected)
        raise InvalidComponent('组件输入或输出名称不匹配，需要' + names)
    for field, dims in expected.items():
        if actual[field] != dims:
            shape = ','.join('N' if d == 'N0' else str(d) for d in dims)
            raise InvalidComponent(f'{field[0]} {field[1]} 形状不匹配，需要 [{shape}]')
    # Both paths are private immutable staging files. Check by path only
    # after rejecting external data. Never execute a prediction here.
    try:
        # ORT alone may only warn when the declared output shape conflicts
        # with the operations in the graph. Require shape inference as well.
        onnx.checker.check_model(str(candidate), full_check=True)
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_DISABLE_ALL
        options.enable_cpu_mem_arena = False
        options.log_severity_level = 4
        ort.InferenceSession(str(candidate), sess_options=options, providers=['CPUExecutionProvider'])
    except Exception:
        raise InvalidComponent('ONNX 计算图校验或加载失败，请检查算子、版本及权重完整性') from None


def main():
    # Only the JSON result belongs on stdout, including on native loader errors.
    out = os.fdopen(os.dup(sys.stdout.fileno()), 'wb')
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    try:
        if len(sys.argv) != 4:
            raise InvalidComponent('组件校验参数不完整')
        validate(sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3]))
        result = {'ok': True}
    except InvalidComponent as exc:
        result = {'error': str(exc)}
    except ImportError:
        result = {'error': '视觉环境缺少 ONNX 组件校验依赖'}
    except Exception:
        result = {'error': '无法校验模型组件，请检查 ONNX 文件与推理环境'}
    out.write(json.dumps(result).encode() + b'\n')
    out.close()


if __name__ == '__main__':
    main()
