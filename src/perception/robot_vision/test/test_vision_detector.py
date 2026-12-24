"""CPU regressions. --fixture /tmp/vision-test.onnx writes a tiny synthetic detector."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from robot_vision.detector import Detector, _input_size, _layout, _metadata, _size_guard, providers


def fixture(path, *, rows_first=False, dynamic=False, task="detect"):
    """Synthetic boxes for testing only. Confidence varies with input brightness."""
    from onnx import TensorProto, helper, numpy_helper

    # Two overlapping boxes in class 0 and one separate box in class 1.
    predictions = np.array([[[20, 32, 3.2, 3.2, .95, .01],
                             [20.25, 32, 3.2, 3.2, .85, .04],
                             [44, 32, 3.2, 3.2, .02, .9]]], dtype=np.float32)
    gain = np.array([[[0, 0, 0, 0, .2, .2]]], dtype=np.float32)
    if not rows_first:
        predictions = predictions.transpose(0, 2, 1)
        gain = gain.transpose(0, 2, 1)
    initializers = [numpy_helper.from_array(value, name) for name, value in (
        ("predictions", predictions), ("gain", gain), ("base", 1.0 - gain))]
    shape = [1, 3, "h", "w"] if dynamic else [1, 3, 64, 64]
    graph = helper.make_graph([
        helper.make_node("ReduceMean", ["images"], ["avg"], keepdims=0),
        helper.make_node("Mul", ["avg", "gain"], ["delta"]),
        helper.make_node("Add", ["delta", "base"], ["factor"]),
        helper.make_node("Mul", ["factor", "predictions"], ["output0"]),
    ], "synthetic_test_fixture", [
        helper.make_tensor_value_info("images", TensorProto.FLOAT, shape)
    ], [
        helper.make_tensor_value_info("output0", TensorProto.FLOAT, list(predictions.shape))
    ], initializers)
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 13)], ir_version=8)
    helper.set_model_props(model, {"task": task, "names": "{0: 'unbound', 1: 'bound'}"})
    path.write_bytes(model.SerializeToString())


class DetectorTest(unittest.TestCase):
    @staticmethod
    def fake(rows, *, rows_first=False):
        out = np.array([rows], np.float32)
        if not rows_first:
            out = out.transpose(0, 2, 1)
        session = unittest.mock.Mock()
        session.get_inputs.return_value = [unittest.mock.Mock(
            shape=[1, 3, 64, 64], type='tensor(float)')]
        session.get_inputs.return_value[0].name = 'images'
        session.get_outputs.return_value = [unittest.mock.Mock(type='tensor(float)')]
        session.get_providers.return_value = ['CPUExecutionProvider']
        session.run.return_value = [out]
        with patch('robot_vision.detector._open', return_value=(session, {'names': ['u', 'b']})):
            return Detector('test.onnx', device='cpu'), session

    def test_labels_from_export(self):
        for names in ["{1: 'b', 0: 'u'}", '["u","b"]', '{"1":"b","0":"u"}']:
            self.assertEqual(_metadata({'names': names})['names'], ['u', 'b'])
        for prop in [{'task': 'pose'}, {'task': 'segment'}, {'task': 'classify'},
                     {'nms': 'True'}, {'args': "{'nms': True}"}, {'end2end': 'true'},
                     {'names': '{0:"x", 2:"y"}'}, {'names': 'unknown'}]:
            with self.subTest(prop=prop), self.assertRaises(ValueError):
                _metadata(prop)

    def test_ambiguous_layout_rejected(self):
        for shape, names in [((1, 6, 6), ['u', 'b']), ((1, 300, 6), []),
                             ((1, 300, 6), ['u', 'b']), ((1, 7, 8400), ['u', 'b']),
                             ((1, 3, 2, 1), []), ((2, 6, 8400), [])]:
            with self.subTest(shape=shape), self.assertRaises(ValueError):
                _layout(shape, names, 640, 640)
        self.assertEqual(_layout((1, 6, 8400), [], 640, 640)[1], ['class_0', 'class_1'])

    def test_tensor_limits(self):
        self.assertEqual(_input_size([1, 3, 'h', 384]), (384, 640))
        for shape in ([1, 3, 128, 4096], [2, 3, 640, 640], [1, 640, 640, 3]):
            with self.assertRaises(ValueError):
                _input_size(shape)
        for dims in ([100000, 100000], [0, 1 << 40], [-2]):
            with self.assertRaises(ValueError):
                _size_guard(dims)

    def test_original_coordinates_rgb_padding_and_class_aware_nms(self):
        rows = [[20, 32, 12, 12, .91, .02], [21, 32, 12, 12, .81, .02],
                [20, 32, 12, 12, .01, .93], [40, 32, 12, 12, .11, .01]]
        rgb = np.zeros((64, 128, 3), dtype=np.uint8)
        rgb[:, :, 0] = 255
        for rows_first in (True, False):
            detector, session = self.fake(rows, rows_first=rows_first)
            result = detector.detect(rgb, .5, .45)
            self.assertEqual([x['class_id'] for x in result], [1, 0])
            self.assertEqual(result[0]['box'], [28, 20, 52, 44])
            self.assertEqual(result[0]['center'], [40, 32])
            json.dumps(result, allow_nan=False)
            tensor = session.run.call_args.args[1]['images']
            self.assertEqual(tensor.shape, (1, 3, 64, 64))
            self.assertEqual(tensor.dtype, np.float32)
            np.testing.assert_allclose(tensor[0, :, 0, 0], 114 / 255)
            np.testing.assert_allclose(tensor[0, :, 20, 20], [1, 0, 0])

    def test_invalid_rows_and_padding_clipped(self):
        rows = [[16, 32, 6, 6, .9, .02], [4, 32, 2, 2, .84, .05],
                [24, 32, 2, 3, np.nan, .02], [32, np.inf, 3, 4, .7, .1],
                [36, 32, -7, 4, .9, .02]]
        detector, _ = self.fake(rows)
        result = detector.detect(np.zeros((128, 64, 3), np.uint8), .5, .4)
        self.assertEqual(len(result), 1)
        self.assertEqual(result[0]['box'], [0, 58, 6, 70])
        self.assertEqual(result[0]['center'], [3, 64])

    def test_invalid_inputs(self):
        detector, _ = self.fake([[16, 32, 6, 6, .9, .02]])
        rgb = np.zeros((32, 32, 3), np.uint8)
        for image, conf, iou in [(rgb, -1, .3), (rgb, .3, float('nan')),
                                 (rgb[:, :, 1], .5, .5), (rgb[:0], .5, .5),
                                 (rgb.astype(np.float32), .5, .5)]:
            with self.assertRaises(ValueError):
                detector.detect(image, conf, iou)

    def test_empty_result_is_valid(self):
        detector, session = self.fake([[16, 32, 6, 6, .9, .02]])
        image = np.zeros((32, 32, 3), np.uint8)
        self.assertEqual(detector.detect(image, .99, .4), [])
        session.run.return_value = [np.full((1, 6, 1), np.nan, dtype=np.float32)]
        self.assertEqual(detector.detect(image, .5, .4), [])


@unittest.skipUnless(importlib.util.find_spec('onnx') and importlib.util.find_spec('onnxruntime'),
                     'ONNX and ONNX Runtime required for real session tests')
class RuntimeTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name, 'test.onnx')

    def test_real_cpu_model(self):
        self.assertIn('cpu', providers())
        for dynamic in (False, True):
            fixture(self.path, rows_first=dynamic, dynamic=dynamic)
            model = Detector(self.path, 'cpu')
            self.assertEqual(model.info['width'], 640 if dynamic else 64)
            self.assertEqual(model.info['device'], 'cpu')
            self.assertEqual(model.info['names'], ['unbound', 'bound'])
            rgb = np.zeros((128, 128, 3), np.uint8)
            dark = model.detect(rgb, .5, .5)
            bright = model.detect(rgb + 255, .5, .5)
            self.assertEqual(len(dark), 2)
            self.assertEqual(len(bright), 2)
            if not dynamic:
                # Keep the preview fixture small and centered on the same pixels.
                np.testing.assert_allclose(dark[0]['box'], [36.8, 60.8, 43.2, 67.2], atol=.01)
            self.assertLess(dark[0]['score'], bright[0]['score'])

    def test_model_validation(self):
        import onnx
        fixture(self.path, task='segment')
        with self.assertRaises(ValueError):
            Detector(self.path)
        fixture(self.path)
        model = onnx.load(str(self.path))
        model.graph.node[0].domain = 'nonstandard'
        self.path.write_bytes(model.SerializeToString())
        with self.assertRaisesRegex(ValueError, '自定义'):
            Detector(self.path)
        fixture(self.path)
        model = onnx.load(str(self.path))
        model.graph.initializer[0].data_location = onnx.TensorProto.EXTERNAL
        self.path.write_bytes(model.SerializeToString())
        with self.assertRaisesRegex(ValueError, '外部'):
            Detector(self.path)
        fixture(self.path)
        with patch('robot_vision.detector.providers', return_value=['cpu']):
            with self.assertRaisesRegex(ValueError, 'CUDA'):
                Detector(self.path, 'cuda')


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--fixture':
        fixture(Path(sys.argv[2]))
    else:
        unittest.main()
