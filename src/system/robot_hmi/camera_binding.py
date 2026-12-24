"""Match an operator-confirmed RGB calibration to a D435i at connection time."""
from copy import deepcopy
import re
import subprocess

from d435i_factory import read_factory


def automatic(cfg):
    return cfg.get('camera_binding') == 'match_factory'


def _compare(expected, actual, tolerance, field):
    import numpy as np
    a, b = np.asarray(expected, dtype=float), np.asarray(actual, dtype=float)
    if (a.shape != b.shape or not np.isfinite(b).all()
            or not np.allclose(a, b, atol=tolerance, rtol=0)):
        raise ValueError(f'D435i {field}与原标定不匹配，请核对相机或重新标定')


def _intrinsics(expected, measured, name):
    for key in ('width', 'height', 'fps', 'distortion_model'):
        if measured[key] != expected[key]:
            raise ValueError(f'D435i {name}图像规格或畸变模型与原标定不匹配')
    _compare(expected['K'], measured['K'], .01, name + '内参')
    _compare(expected['coeffs'], measured['coeffs'], 1e-5, name + '畸变系数')


def match(cfg, actual):
    """Keep the custom OpenCV intrinsics. Use measured factory fields for this session."""
    import numpy as np
    serial = actual['serial']
    cam = cfg['camera']
    if (not isinstance(serial, str) or not re.fullmatch('[0-9]{6,24}', serial)
            or cam['serial'] not in (None, serial) or cam['rgb']['serial'] not in (None, serial)):
        raise ValueError('D435i 序列号与现场配置不符')
    camera, stereo, metadata = (deepcopy(cfg[k]) for k in ('camera', 'stereo', 'source_metadata'))
    for key, name in (('factory_rgb', '彩色'), ('depth', '深度')):
        _intrinsics(camera[key], actual[key], name)
        camera[key] = actual[key]
    _compare(camera['depth_scale_m'], actual['depth_scale_m'], 1e-8, '深度单位')
    camera['depth_scale_m'] = actual['depth_scale_m']
    camera['serial'] = camera['rgb']['serial'] = serial
    for key, name in (('left', '左红外'), ('right', '右红外')):
        ir = stereo[key]
        expected = dict(ir, fps=30, K=[[ir['fx'], 0, ir['cx']], [0, ir['fy'], ir['cy']], [0, 0, 1]])
        _intrinsics(expected, actual[key], name)
        k = actual[key]['K']
        ir.update(fx=k[0][0], fy=k[1][1], cx=k[0][2], cy=k[1][2], coeffs=actual[key]['coeffs'])
    _intrinsics(metadata['left_ir_intrinsics'], actual['left'], '红外配准')
    metadata['left_ir_intrinsics'] = actual['left']
    lr = actual['left_to_right']
    baseline = -lr['translation_m'][0]
    if baseline <= 0:
        raise ValueError('D435i 左右红外方向或基线无效')
    _compare(stereo['baseline_m'], baseline, 1e-5, '双目基线')
    stereo['baseline_m'] = baseline
    rotation = np.asarray(lr['rotation_column_major']).reshape(3, 3, order='F').tolist()
    _compare(stereo['left_to_right']['rotation'], rotation, 1e-6, '双目旋转')
    _compare(stereo['left_to_right']['translation_m'], lr['translation_m'], 1e-5, '双目平移')
    stereo['left_to_right'] = dict(rotation=rotation, translation_m=lr['translation_m'])
    for suffix, tol in [('rotation_column_major', 1e-6), ('translation_m', 1e-5)]:
        key = 'depth_to_color_' + suffix
        _compare(camera[key], actual['depth_to_color'][suffix], tol, '深度到彩色外参')
        camera[key] = actual['depth_to_color'][suffix]
        _compare(metadata['depth_to_ir_left'][suffix], actual['depth_to_ir_left'][suffix], tol, '左红外配准')
    metadata['depth_to_ir_left'] = actual['depth_to_ir_left']
    return dict(camera=camera, stereo=stereo, source_metadata=metadata)


def probe(cfg):
    try:
        return match(cfg, read_factory(cfg['camera']['serial']))
    except subprocess.TimeoutExpired as error:
        raise ValueError('读取 D435i 出厂参数超时，请检查 USB 连接') from error
    except (KeyError, IndexError, TypeError, OverflowError) as error:
        raise ValueError('D435i 参数结构不完整，请核对出厂标定与参考配置') from error
    except OSError as error:
        raise ValueError('无法运行 D435i 出厂参数读取工具，请检查 SDK 和 g++') from error
