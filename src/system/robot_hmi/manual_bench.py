"""Offline exercise of the manual command protocol.

The service owns one in-memory bench, independent of telemetry, the 3D model,
drivers and ROS. There is deliberately no device transport or hardware switch.
"""
from collections import deque
from copy import deepcopy
import math
import secrets
import threading
import time

from manual_protocol import (arm_command, binding_request, chassis_ack, chassis_commands,
                             chassis_complete)


class Conflict(Exception):
    """The operator needs to inspect the current state before another action."""


BLOCKERS = ('独立运动许可未接入', '底盘停稳与停车反馈未核验', '绑扎枪只有触发位')
DIRECTIONS = {'forward': '前进', 'back': '后退', 'left': '左移', 'right': '右移'}
FIELDS = {
    'begin': set(), 'end': set(), 'reset': set(), 'stop': set(),
    'chassis': {'direction', 'amount', 'speed'}, 'arm': {'joint', 'delta_deg'},
    'initialize': {'operator_confirmed'}, 'trigger': {'operator_confirmed'},
    'confirm': {'operator_confirmed'},
}


class ManualBench:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.events = deque(maxlen=12)
        self._clear(False)
        self.revision = secrets.token_hex(12)

    def _clear(self, active):
        self.active = active
        self.events.clear()
        self.phase, self.due = 'idle', 0.
        self.x_index, self.y_mm = 0, 0
        self.joints = [0.] * 6
        self.binding = 'initial'
        self.session = secrets.randbelow(2**52) + 1
        self.request_id = 0
        self.exchange = {}

    def _record(self, message):
        self.revision = secrets.token_hex(12)
        self.events.appendleft(message)

    def _snapshot(self, now):
        return dict(target='bench', hardware_locked=True, blockers=list(BLOCKERS),
                    active=self.active, revision=self.revision, phase=self.phase,
                    remaining_ms=max(0, math.ceil((self.due-now)*1000)),
                    x_index=self.x_index, y_mm=self.y_mm, joints_deg=list(self.joints),
                    binding=self.binding, trigger=self.binding == 'high',
                    events=list(self.events), exchange=deepcopy(self.exchange))

    def state(self):
        with self.lock:
            now = self.clock()
            self._advance(now)
            return self._snapshot(now)

    def submit(self, data):
        if not isinstance(data, dict) or data.get('target') != 'bench':
            raise PermissionError('实机下发已锁定，仅支持离线联调')
        action = data.get('action')
        if (not isinstance(action, str) or action not in FIELDS
                or set(data) != {'action', 'target', 'revision'} | FIELDS[action]
                or not isinstance(data['revision'], str)):
            raise ValueError('联调请求字段无效')
        with self.lock:
            now = self.clock()
            self._advance(now)
            if data['revision'] != self.revision:
                raise Conflict('联调状态已变化，请刷新并重新核对')
            if action == 'begin':
                if self.active:
                    raise Conflict('本机联调已经开始')
                self._clear(True)
                self._record('已开始离线联调，所有反馈均为模拟值')
            elif not self.active:
                raise Conflict('请先开始离线联调')
            elif action in ('end', 'reset'):
                self._clear(action == 'reset')
                self._record('已重置联调数据' if self.active else '已结束联调')
            elif action == 'stop':
                if self.phase not in ('chassis', 'arm'):
                    raise Conflict('当前没有可取消的联调移动')
                self.phase, self.due = 'idle', 0.
                self.exchange['cancelled'] = True
                self._record('已取消模拟移动，保留上次位置')
            elif self.phase != 'idle':
                raise Conflict('联调动作进行中，请等待本次反馈')
            elif self.binding == 'review' and action != 'confirm':
                raise Conflict('请先核对上次模拟触发的结果')
            elif action == 'chassis':
                self._chassis(now, data['direction'], data['amount'], data['speed'])
            elif action == 'arm':
                msg = arm_command(self.joints, data['joint'], data['delta_deg'])
                self.exchange = dict(channel='arm', movej=msg)
                self.phase, self.due = 'arm', now + .5
                self._record(f"模拟 J{data['joint']} 点动 {data['delta_deg']:+g}°")
            else:
                self._binding(now, action, data['operator_confirmed'])
            return self._snapshot(now)

    def _chassis(self, now, direction, amount, speed):
        commands = chassis_commands(direction, amount, speed)
        horizontal = direction in ('left', 'right')
        # Only in memory. Rehearse the manual bridge's ordered ACKs. A positive
        # parameter/trigger ACK is separate from a later axis completion event.
        replies = []
        for command in commands:
            reply = f"cmd={command['cmd']};ok=1"
            if not chassis_ack(command, reply):
                raise Conflict('底盘联调应答不匹配')
            replies.append(reply)
        self.exchange = dict(channel='chassis', commands=commands, acks=replies,
                             direction=direction, complete=None)
        distance = amount * 150 if horizontal else amount
        self.phase, self.due = 'chassis', now + min(2., max(.6, distance/speed))
        unit = '根' if horizontal else 'mm'
        self._record(f'模拟{DIRECTIONS[direction]} {amount} {unit} · {speed} mm/s')

    def _binding(self, now, action, confirmed):
        required = {'initialize': 'initial', 'trigger': 'ready', 'confirm': 'review'}
        if self.binding != required[action]:
            raise Conflict('绑扎枪阶段不匹配，禁止重复触发或跳过核对')
        request_id = self.request_id + (action == 'trigger')
        msg = binding_request(action, self.session, request_id, confirmed)
        self.exchange = dict(channel='binding', request=msg)
        if action == 'initialize':
            self.binding = 'ready'
            self._record('模拟枪初始化核对完成 · M62.0 为 0')
        elif action == 'trigger':
            self.request_id = request_id
            self.binding, self.phase, self.due = 'high', 'binding', now + 3.
            self._record(f'模拟单次触发 #{request_id} · M62.0 置 1')
        else:
            self.binding = 'ready'
            self._record(f'已人工核对模拟触发 #{request_id}')

    def _advance(self, now):
        if self.phase == 'idle' or now < self.due:
            return
        if self.phase == 'binding':
            self.binding = 'review'
            self._record('模拟 PLC 已清零 M62.0，等待人工核对')
        elif self.phase == 'arm':
            self.joints = [round(math.degrees(q), 6) for q in self.exchange['movej']['position']]
            self._record('模拟关节已到目标角度')
        else:
            direction = self.exchange['direction']
            lateral = direction in ('left', 'right')
            complete = 'horizontal' if lateral else 'longitudinal'
            if not chassis_complete(direction, complete):
                raise Conflict('底盘联调完成轴不匹配')
            self.exchange['complete'] = complete
            amount = int(self.exchange['commands'][0]['value'])
            if lateral:
                self.x_index += amount if direction == 'right' else -amount
            else:
                self.y_mm += amount if direction == 'forward' else -amount
            self._record(f'模拟{DIRECTIONS[direction]}结束 · 已收到对应轴完成信号')
        self.phase, self.due = 'idle', 0.
