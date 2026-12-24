"""Route confirmed local requests to ROS on the executor thread only."""
from concurrent.futures import Future, TimeoutError
import secrets
import threading
import time

from manual_bench import Conflict
from real_arm import RealArm
from real_plc import ACTIONS, BRIDGE, SITE, RealPLC

CHANNELS = {'arm': (('arm', '/'), RealArm), 'plc': (BRIDGE, RealPLC)}
STOPS = {'arm_stop', 'chassis_stop'}
FIELDS = {'arm': {'joint', 'delta_deg'}, 'chassis': {'direction', 'amount', 'speed'},
          **{k: set() for k in (*ACTIONS, *STOPS, 'auto_stop')},
          'single': {'point_id'}, 'auto': {'point_id'}}
FIXED = {'single': '待核验现场六维位姿并接入单点执行器',
         'auto': '缺少绑扎完成反馈和整机调度程序',
         'auto_stop': '没有由本站启动的自动作业'}


def validate(data):
    if type(data) is not dict or data.get('target') != 'real':
        raise ValueError('仅接受真机控制请求')
    action = data.get('action')
    if (type(action) is not str or action not in FIELDS or
            set(data) != {'target', 'action', 'revision', 'operator_confirmed'} | FIELDS[action] or
            type(data['revision']) is not str or not data['revision'] or
            data['operator_confirmed'] is not True):
        raise ValueError('请核对真机操作及参数')
    fields = {k: data[k] for k in FIELDS[action]}
    if action in ACTIONS:
        fields['operator_confirmed'] = True
    return action, data['revision'], fields


def locked(reason):
    return dict(target='real', reasons=dict.fromkeys(FIELDS, reason),
                busy=False, message=reason, revision='locked')


class RealControl:
    """No command queue. A stop preempts an unprocessed request."""
    def __init__(self, node, cache, clock=time.monotonic):
        self.node, self.cache, self.clock = node, cache, clock
        self.links = {}
        self.lock = threading.Lock()
        self.pending = None
        self.snapshot = locked('等待现场控制状态')
        self.key = self.last_link = None
        self.updated = self.scan_at = -float('inf')
        self.timer = node.create_timer(.04, self._tick)

    def state(self):
        with self.lock:
            if self.clock() - self.updated > .8:
                return locked('控制状态过期，等待 ROS 更新')
            return self.snapshot

    def submit(self, data):
        action, revision, fields = validate(data)
        result = Future()
        with self.lock:
            if self.pending:
                if action not in STOPS or self.pending[0] in STOPS:
                    raise Conflict('有指令正在受理，请勿重复操作')
                self.pending[-1].set_exception(Conflict('停止请求已取消待发动作'))
            self.pending = action, revision, fields, self.clock(), result
        try:
            return result.result(timeout=.6)
        except TimeoutError:
            if result.cancel():
                raise Conflict('受理超时，指令未发送') from None
            raise Conflict('应答超时，请核对设备，禁止重复下发') from None

    def _discover(self):
        if len(self.links) == len(CHANNELS) or self.clock() < self.scan_at:
            return
        self.scan_at = self.clock() + 1.
        graph = self.node.get_node_names_and_namespaces()
        if graph.count(SITE) == 1:
            for key, (driver, adapter) in CHANNELS.items():
                if (key not in self.links and graph.count(driver) == 1
                        and not self.cache.devices.owned(key)):
                    self.links[key] = adapter(self.node, self.cache)

    def _refresh(self):
        reasons = dict(FIXED, arm='需要现场运动许可和可控机械臂驱动',
                       arm_stop='未接入机械臂停止服务',
                       chassis='需现场手动桥、停稳反馈和独立停车回路',
                       chassis_stop='未接入现场停车服务',
                       **dict.fromkeys(ACTIONS, '需绑扎控制桥和独立现场许可'))
        states = {k: v.state() for k, v in self.links.items()}
        for state in states.values():
            reasons.update(state['reasons'])
        if states.get('plc', {}).get('busy'):
            reasons['arm'] = '请先核对底盘或绑扎枪动作结果'
        if states.get('arm', {}).get('busy'):
            for k in ('chassis', *ACTIONS):
                reasons[k] = '请等待机械臂停稳并解除授权'
        key = (tuple(reasons.items()), tuple((k,v['token'],v['busy']) for k,v in states.items()))
        if key != self.key or self.clock() - self.issued >= 30.:
            self.issued = self.clock()
            self.revision, self.key = secrets.token_hex(16), key
        status = dict(target='real', revision=self.revision, reasons=reasons,
                      busy=any(v['busy'] for v in states.values()),
                      message=states.get(self.last_link, {}).get('message', ''))
        with self.lock:
            self.snapshot, self.updated = status, self.clock()
        return status

    def _tick(self):
        with self.lock:
            if not self.pending and self.clock() - self.updated < .12:
                return
            request, self.pending = self.pending, None
        future = request[-1] if request else None
        try:
            self._discover()
            status = self._refresh()
            if not request or not future.set_running_or_notify_cancel():
                return
            action, revision, fields, when, _ = request
            if self.clock() - when > .4:
                raise Conflict('请求超时，未下发')
            if status['reasons'][action]:
                raise Conflict(status['reasons'][action])
            if action not in STOPS and revision != status['revision']:
                raise Conflict('设备状态已变化，请重新核对')
            key = 'arm' if action in ('arm', 'arm_stop') else 'plc'
            self.key = None
            receipt = self.links[key].submit(action, fields)
            self.last_link = key
            reply = self._refresh()
            future.set_result(dict(reply, message=receipt or reply['message']))
        except (Conflict, ValueError) as error:
            if future and future.running():
                future.set_exception(error)
            else:
                self._unavailable(future)
        except Exception:
            self._unavailable(future)

    def _unavailable(self, future):
        self.key = None
        with self.lock:
            self.snapshot, self.updated = locked('控制驱动状态异常，请检查现场接口'), self.clock()
        if future and not future.done():
            future.set_exception(Conflict('接口异常，请现场核对，禁止重复下发'))
