"""Offline only. RealMan RML63-III-B inverse kinematics for the simulated CAD jaw."""
import ctypes as ct
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import threading

HERE = Path(__file__).resolve().parent
LIB = HERE.parents[2] / 'third_party/arm_sdk/lib/linux_x86_64/libapi_cpp.so'
# Headers and binary are a matched set. See third_party/arm_sdk/README.md.
LIB_SHA256 = 'a55eb1f6195cc658743a2fb2fb1a6f76b017aa7e44b16927192bc70d6e0ffedb'
SOLVER = 'RealMan SDK · RML63-III-B'
OUTSIDE = '超出执行范围'
UNAVAILABLE = '睿尔曼离线 SDK 不可用，请检查项目内的 Linux x86_64 算法库'
INVALID = '仿真目标位姿、抬枪距离或关节角无效'
_GATE = threading.Lock()


# SDK v1.1.3, rm_define.h. ARM_DOF is 7 even for the six-axis RML63.
_Joints = ct.c_float * 7


class _Pose(ct.Structure):
    _fields_ = [('xyz', ct.c_float * 3), ('wxyz', ct.c_float * 4), ('rpy', ct.c_float * 3)]


class _Params(ct.Structure):
    _fields_ = [('seed', _Joints), ('pose', _Pose), ('flag', ct.c_uint8)]


def _load():
    if hashlib.sha256(LIB.read_bytes()).hexdigest() != LIB_SHA256:
        raise RuntimeError(UNAVAILABLE)
    sdk = ct.CDLL(str(LIB))
    sdk.rm_algo_init_sys_data.argtypes = [ct.c_int, ct.c_int]
    sdk.rm_algo_init_sys_data.restype = None
    sdk.rm_algo_inverse_kinematics.argtypes = [ct.c_void_p, _Params, ct.POINTER(ct.c_float)]
    sdk.rm_algo_inverse_kinematics.restype = ct.c_int
    sdk.rm_algo_forward_kinematics.argtypes = [ct.c_void_p, ct.POINTER(ct.c_float)]
    sdk.rm_algo_forward_kinematics.restype = _Pose
    # RM_MODEL_RM_63_III_E, RM_MODEL_RM_B_E. Null handle for all calculations.
    sdk.rm_algo_init_sys_data(4, 0)
    return sdk


def _model():
    with (HERE / 'resources/model.js').open(encoding='utf-8') as stream:
        return json.loads(stream.readline(16384).strip().removeprefix('const studioK=').removesuffix(';'))


def _valid(q, model):
    return len(q) == 6 and all(lo <= a <= hi for a, (lo, hi) in zip(q, model['limits']))


def _request(payload):
    def number(value):
        return type(value) in (float, int) and -1e9 < value < 1e9

    def vector(value, size):
        return isinstance(value, list) and len(value) == size and all(map(number, value))

    if not isinstance(payload, dict) or set(payload) - {'R_B_G'} != {'target_mm', 'lift_mm', 'q_rad'}:
        return False
    if 'R_B_G' in payload:
        r = payload['R_B_G']
        if not isinstance(r, list) or len(r) != 3 or not all(vector(row, 3) for row in r):
            return False
        # Unit orthogonal axes, right-handed (reject reflections).
        a, b, c = r
        normal = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
        if (any(abs(math.hypot(*row) - 1) > 1e-6 for row in r)
                or abs(sum(u * v for u, v in zip(a, b))) > 1e-6 or math.dist(c, normal) > 1e-6):
            return False
    lift = payload['lift_mm']
    return (vector(payload['target_mm'], 3) and vector(payload['q_rad'], 6)
            and number(lift) and 50 <= lift <= 200 and int(lift) == lift)


def _wxyz(rotation):
    # Each row below is 4*q[i]*q. Use the longest to stay well conditioned
    # near pi, where taking the square root of the trace loses precision.
    (a, b, c), (d, e, f), (g, h, i) = rotation
    rows = ((1+a+e+i, h-f, c-g, d-b), (h-f, 1+a-e-i, b+d, c+g),
            (c-g, b+d, 1-a+e-i, f+h), (d-b, c+g, f+h, 1-a-e+i))
    q = max(rows, key=lambda row: math.hypot(*row))
    norm = math.hypot(*q)
    return tuple(x / norm for x in q)


def _flange(model, target, rotation=None):
    # RebarPose gives the orientation of Abc, parallel to link6. Apply that
    # rotation to the simulated jaw offset in all three axes. Only manual
    # examples use Studio's downward pose, yawed pi into the arm Base frame.
    if rotation is None:
        c, s = -model['ori'][0], -model['ori'][3]
        rotation = ((c, s, 0), (s, -c, 0), (0, 0, -1))
    offset = model['jaw'][3:12:4]
    flange = [p - sum(u * v for u, v in zip(row, offset)) for p, row in zip(target, rotation)]
    return flange, _wxyz(rotation)


def _solve(sdk, model, payload):
    q, lift = payload['q_rad'], payload['lift_mm']
    if not _valid(q, model):
        return {'ok': False, 'error': INVALID}
    (x, y, z), quat = _flange(model, payload['target_mm'], payload.get('R_B_G'))
    steps = math.ceil(lift / 2)
    path, max_error = [], 0.
    for i in range(steps + 1):
        goal = (x, y, z + lift * (steps - i) / steps)
        params = _Params()
        params.seed = _Joints(*map(math.degrees, q))
        params.pose.xyz[:] = [v / 1000 for v in goal]
        params.pose.wxyz[:] = quat
        params.flag = 0
        out = _Joints()
        code = sdk.rm_algo_inverse_kinematics(None, params, out)
        new = list(map(math.radians, out[:6]))
        if code or not _valid(new, model):
            return {'ok': False, 'error': OUTSIDE, 'sample': i, 'sdk_code': code}
        if i and max(abs(a - b) for a, b in zip(q, new)) > math.radians(12):
            return {'ok': False, 'error': '垂直路径关节解不连续', 'sample': i}
        fk = sdk.rm_algo_forward_kinematics(None, out)
        error = math.dist(goal, [v * 1000 for v in fk.xyz])
        # q and -q encode the same rotation. Compare all components, including
        # magnitude, so invalid or unnormalised SDK output cannot pass.
        delta = min(math.dist(fk.wxyz, quat), math.dist(fk.wxyz, [-v for v in quat]))
        if not (error <= .05 and delta <= 5e-5):
            return {'ok': False, 'error': 'SDK 正解校验未通过', 'sample': i}
        max_error = max(max_error, error)
        q = new
        path.append(q)
    return {'ok': True, 'path_rad': path, 'solver': SOLVER, 'max_fk_mm': max_error}


def plan(payload):
    """Return an entire checked descent or no path. Never connect to a controller."""
    if not _request(payload):
        return {'ok': False, 'error': INVALID}
    if math.hypot(*payload['target_mm']) > 2000:
        return {'ok': False, 'error': OUTSIDE}
    if not _GATE.acquire(blocking=False):
        return {'ok': False, 'error': '逆解计算中，请稍后重试'}
    try:
        # Isolate global algorithm state and native faults from Studio's server.
        proc = subprocess.run([sys.executable, '-IB', str(Path(__file__).resolve())],
                              input=json.dumps(payload).encode(), capture_output=True,
                              timeout=5, check=True)
        return json.loads(proc.stdout.split(b'IK_RESULT:')[-1].splitlines()[0])
    except (OSError, subprocess.SubprocessError, IndexError, ValueError):
        return {'ok': False, 'error': UNAVAILABLE}
    finally:
        _GATE.release()


if __name__ == '__main__':
    import resource
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    request = json.load(sys.stdin)
    result = _solve(_load(), _model(), request) if _request(request) else {'ok': False, 'error': INVALID}
    print('IK_RESULT:' + json.dumps(result, allow_nan=False), flush=True)
