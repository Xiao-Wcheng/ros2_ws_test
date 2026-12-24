"""In-memory message fields for Studio's manual bench. No transport or ROS node."""
import json
import math
from pathlib import Path


# Mirror the manual subset of chassis_control/s7_address.h. No raw gun or Q3.1.
_DIRECTION = {'left': 8, 'right': 9, 'forward': 10, 'back': 11}
_BIND = {'initialize': 4, 'trigger': 1, 'confirm': 2}
_UINT64_MAX = (1 << 64) - 1


def _integer(value, low, high, label):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f'{label}须为 {low} 到 {high} 的整数')


def _horizontal(direction):
    if type(direction) is not str or direction not in _DIRECTION:
        raise ValueError('请选择前进、后退、左移或右移')
    return direction in ('left', 'right')


def chassis_commands(direction, amount, speed):
    """Two manual setpoints followed by one trigger. Check each ACK in order."""
    if _horizontal(direction):
        _integer(amount, 1, 10, '横移根数')
        distance_cmd, speed_cmd = 13, 15
    else:
        _integer(amount, 1, 500, '纵向步距（mm）')
        distance_cmd, speed_cmd = 12, 14
    _integer(speed, 1, 100, '速度（mm/s）')
    return [
        dict(cmd=distance_cmd, value=float(amount), request_id=0),
        dict(cmd=speed_cmd, value=float(speed), request_id=0),
        dict(cmd=_DIRECTION[direction], value=0.0, request_id=0),
    ]


def chassis_ack(command, text):
    """Manual ACKs have no IDs and by themselves do not indicate completion."""
    if not isinstance(command, dict):
        return False
    cmd, number = command.get('cmd'), command.get('request_id')
    return (type(cmd) is int and 8 <= cmd <= 15 and type(number) is int and number == 0
            and text == f'cmd={cmd};ok=1')


def chassis_complete(direction, text):
    return text == ('horizontal' if _horizontal(direction) else 'longitudinal')


def arm_command(joints_deg, joint, delta_deg):
    """Encode only the JointState payload. No timestamp, permit or enable."""
    _integer(joint, 1, 6, '关节编号')
    if type(delta_deg) not in (int, float) or abs(delta_deg) not in (0.1, 0.5, 1, 2, 5):
        raise ValueError('关节步长须为正负 0.1、0.5、1、2 或 5 度')
    if (not isinstance(joints_deg, (list, tuple)) or len(joints_deg) != 6
            or any(type(q) not in (int, float) or not -360 <= q <= 360 for q in joints_deg)):
        raise ValueError('联调需要六个有效的当前关节角')
    # The first line holds the generated URDF parameters. Never load the meshes.
    with (Path(__file__).parent / 'resources/model.js').open(encoding='utf-8') as stream:
        line = stream.readline(16384).strip()
    limits = json.loads(line.removeprefix('const studioK=').removesuffix(';'))['limits']
    target = list(joints_deg)
    target[joint - 1] += delta_deg
    for i, (current, goal, bounds) in enumerate(zip(joints_deg, target, limits, strict=True)):
        lo, hi = bounds
        if not (lo <= math.radians(current) <= hi and lo <= math.radians(goal) <= hi):
            raise ValueError(f'J{i + 1} 当前角度或目标角度超出模型限位')
    return dict(name=[f'joint{i}' for i in range(1, 7)],
                position=list(map(math.radians, target)), velocity=[], effort=[])


def binding_request(action, session_id, request_id, operator_confirmed):
    """Generate Bind.Request fields exclusively for mock_trigger_only."""
    if type(action) is not str or action not in _BIND:
        raise ValueError('不支持该绑扎联调操作')
    if operator_confirmed is not True:
        raise ValueError('绑扎操作需要本次人工确认')
    _integer(session_id, 1, _UINT64_MAX, '会话编号')
    if action == 'initialize':
        if type(request_id) is not int or request_id != 0:
            raise ValueError('绑扎初始化的请求编号须为 0')
    else:
        _integer(request_id, 1, _UINT64_MAX, '绑扎请求编号')
    return dict(target='mock_trigger_only', session_id=session_id, request_id=request_id,
                operation=_BIND[action], operator_confirmed=operator_confirmed)
