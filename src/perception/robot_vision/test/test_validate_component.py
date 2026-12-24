"""Exercise the replacement validator with small, self-contained ONNX files."""
from importlib.util import find_spec
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from robot_vision import validate_component as vc


@unittest.skipUnless(find_spec('onnx') and find_spec('onnxruntime'), '需要 ONNX 推理环境')
class ComponentTest(unittest.TestCase):
    def setUp(self):
        from onnx import helper as h, TensorProto

        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.builtin = Path(folder.name) / 'local_conv.onnx'
        self.candidate = Path(folder.name) / 'new.upload'

        def info(name, *dims):
            return h.make_tensor_value_info(name, TensorProto.FLOAT, ['N', 2, *dims])

        graph = h.make_graph([
            h.make_node('ReduceMean', [name], [name + '_mean'], axes=[2, 3, 4], keepdims=0)
            for name in ('rgb', 'valid')
        ] + [h.make_node('Add', ['rgb_mean', 'valid_mean'], ['logits'])], 'test',
            [info('rgb', 3, 160, 160), info('valid', 1, 160, 160)], [info('logits')])
        self.model = h.make_model(graph, ir_version=8, opset_imports=[h.make_opsetid('', 17)])
        self.builtin.write_bytes(self.model.SerializeToString())

    def cli(self):
        proc = subprocess.run([sys.executable, '-IB', vc.__file__, 'local_conv',
                               str(self.candidate), str(self.builtin)],
                              timeout=30, capture_output=True, check=True)
        self.assertEqual(len(proc.stdout.splitlines()), 1)
        return json.loads(proc.stdout)

    def rejected(self, message):
        self.candidate.write_bytes(self.model.SerializeToString())
        with self.assertRaisesRegex(vc.InvalidComponent, message):
            vc.validate('local_conv', self.candidate, self.builtin)

    def test_compatible_renamed_batch_and_reordered_inputs(self):
        graph = self.model.graph
        graph.input.reverse()
        for item in [*graph.input, *graph.output]:
            item.type.tensor_type.shape.dim[0].dim_param = 'batch'
        self.candidate.write_bytes(self.model.SerializeToString())
        self.assertEqual(self.cli(), {'ok': True})

    def test_invalid_file_is_one_safe_json_error(self):
        self.candidate.write_bytes(b'broken ONNX')
        result = self.cli()
        self.assertEqual(set(result), {'error'})
        self.assertIn('ONNX', result['error'])
        self.assertNotIn(str(self.candidate.parent), result['error'])

    def test_name_dtype_and_shape_must_match(self):
        from onnx import TensorProto
        item = self.model.graph.output[0]
        item.name = 'wrong'
        self.rejected('名称')
        item.name = 'logits'
        item.type.tensor_type.elem_type = TensorProto.FLOAT16
        self.rejected('float32')
        item.type.tensor_type.elem_type = TensorProto.FLOAT
        dims = item.type.tensor_type.shape.dim
        dims[0].dim_param = 'independent'
        self.rejected('形状')
        dims[0].dim_value = 1
        self.rejected('形状')
        dims[0].dim_param = 'N'
        dims[1].dim_value = 3
        self.rejected('形状')

    def test_rejects_external_data_before_session_creation(self):
        from onnx import TensorProto
        tensor = self.model.graph.initializer.add()
        tensor.data_location = TensorProto.EXTERNAL
        tensor.external_data.add(key='location', value='other.weights')
        self.rejected('外部权重')

    def test_rejects_custom_and_invalid_operators(self):
        node = self.model.graph.node[0]
        node.domain = 'custom'
        self.rejected('自定义')
        node.domain = ''
        node.op_type = 'NotARealOp'
        self.rejected('计算图')

    def test_declared_shape_does_not_hide_a_different_output_rank(self):
        for node in self.model.graph.node[:2]:
            for attr in node.attribute:
                if attr.name == 'keepdims':
                    attr.i = 1
        self.rejected('计算图')

    def test_slot_and_baseline_must_match(self):
        for key in ('unknown', 'single_class'):
            with self.subTest(key=key), self.assertRaisesRegex(vc.InvalidComponent, '组件'):
                vc.validate(key, self.candidate, self.builtin)


if __name__ == '__main__':
    unittest.main()
