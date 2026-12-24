"""One confirmed joint step through the existing external arm_control driver.

All calls run on the same ROS executor as feedback and interlock callbacks.
Studio does not produce a permit, start a motion driver or retry a command.
"""
import math
import secrets
import time

from manual_protocol import arm_command


_DRIVER = ('arm', '/')
_MOVE = '/arm/movej'
_PERMIT = '/arm/interlock'
_SERVICES = {'/arm/stop': 'std_srvs/srv/Trigger', '/arm/enable': 'std_srvs/srv/SetBool'}
_IDLE = 'mode=hardware moving=0 armed=0 fault=0 controller_busy=0 state='
_ARMED = 'mode=hardware moving=0 armed=1 fault=0 controller_busy=0 state=enabled for one target'


def _require(valid, reason):
    if not valid:
        raise ValueError(reason)


def _owner(endpoint):
    return endpoint.node_name, endpoint.node_namespace


def _gid(endpoint):
    gid = bytes(endpoint.endpoint_gid)
    _require(any(gid), '无法识别机械臂通信端点')
    return gid


class RealArm:
    def __init__(self, node, cache, *, interlock_source='/site_interlock', clock=time.monotonic, types=None):
        if types is None:
            from sensor_msgs.msg import JointState
            from std_msgs.msg import Bool
            from std_srvs.srv import SetBool, Trigger
            types = JointState, Bool, SetBool, Trigger
        self.JointState, boolean, self.Enable, self.Stop = types
        self.node, self.cache, self.clock = node, cache, clock
        self.me = (node.get_name(), node.get_namespace())
        self.interlock_source = interlock_source
        self.permit_gid = None
        self.permit_time = float('-inf')
        self.continuous = False
        self.generation = 0
        self.phase = 'idle'
        self.message = ''
        self.publisher = self.future = self.identity = None
        self.token = secrets.token_hex(12)
        self.enable = node.create_client(self.Enable, '/arm/enable')
        self.stop = node.create_client(self.Stop, '/arm/stop')
        self.listener = node.create_subscription(boolean, _PERMIT, self._heartbeat, 1)
        self.timer = node.create_timer(.05, self._tick)

    def _permit_source(self):
        sources = self.node.get_publishers_info_by_topic(_PERMIT)
        _require(len(sources) == 1 and _owner(sources[0]) not in (_DRIVER, self.me),
                 '需要唯一的外部机械臂运动许可')
        name, namespace = _owner(sources[0])
        _require(namespace.rstrip('/') + '/' + name == self.interlock_source,
                 '机械臂运动许可来源不符')
        return _gid(sources[0])

    def _heartbeat(self, msg):
        # Bool has no application timestamp. Require a continuing stream, not
        # one latched true or a single true received after a source change.
        now = self.clock()
        try:
            gid = self._permit_source() if msg.data is True else None
        except Exception:
            gid = None
        self.continuous = bool(gid and gid == self.permit_gid and 0 <= now-self.permit_time < .5)
        if not self.continuous and (self.permit_gid or gid):
            self.generation += 1
        self.permit_time, self.permit_gid = now, gid

    def _driver(self):
        gids = []
        for topic in ('/arm/status', '/arm/joint_states'):
            sources = self.node.get_publishers_info_by_topic(topic)
            _require(len(sources) == 1 and _owner(sources[0]) == _DRIVER,
                     '等待唯一的机械臂驱动及六轴反馈')
            gids.append(_gid(sources[0]))
        return tuple(gids)

    def _services(self, stop_only=False):
        _require(self.stop.service_is_ready(), '机械臂停止服务未就绪')
        if not stop_only:
            _require(self.enable.service_is_ready(), '机械臂未接入运动服务')
        nodes = self.node.get_node_names_and_namespaces()
        _require(nodes.count(_DRIVER) == 1, '机械臂驱动缺失或重名')
        if not stop_only:
            _require(nodes.count(self.me) == 1, 'Studio 控制节点重名')
        wanted = {'/arm/stop'} if stop_only else set(_SERVICES)
        found = set()
        for owner in set(nodes):
            for name, types in self.node.get_service_names_and_types_by_node(*owner):
                if name in wanted:
                    _require(owner == _DRIVER and types == [_SERVICES[name]],
                             '机械臂服务来源冲突')
                    found.add(name)
        _require(wanted == found, '机械臂驱动服务不完整')

    def _feedback(self, driver):
        # Pair the measured sample with the exact two DDS endpoints used by
        # studio_bridge.arm_source. A replacement driver cannot reuse old data.
        with self.cache.lock:
            arm = self.cache.state()['arm']
            _require(arm['fresh'] and arm['mode'] == 'hardware'
                     and max(arm['age_s'], arm['status_age_s']) <= .25,
                     '等待新鲜、无故障的实机六轴反馈')
            samples = [self.cache.cache[k] for k in ('arm', 'status')]
            _require(all(data['source'] == driver for _, data in samples), '机械臂反馈来源已变化')
            return arm['status'], arm['q'], min(t for t, _ in samples)

    def _preflight(self):
        _require(not self.cache.devices.owned('arm'), '当前机械臂连接仅提供反馈')
        _require(self.node.get_parameter('use_sim_time').value is False, '真机需要系统时间')
        driver = self._driver()
        status, q, stamp = self._feedback(driver)
        self._services()
        permit = self._permit_source()
        _require(self.continuous and self.permit_gid == permit
                 and 0 <= self.clock()-self.permit_time < .5, '等待持续有效的机械臂运动许可')
        listeners = self.node.get_subscriptions_info_by_topic(_PERMIT)
        _require(sum(_owner(s) == _DRIVER for s in listeners) == 1, '驱动未接入现场许可')
        consumers = self.node.get_subscriptions_info_by_topic(_MOVE)
        _require(len(consumers) == 1 and _owner(consumers[0]) == _DRIVER,
                 '机械臂运动接收端缺失或冲突')
        writers = self.node.get_publishers_info_by_topic(_MOVE)
        _require(not writers or (self.publisher is not None and len(writers) == 1
                                 and _owner(writers[0]) == self.me),
                 '已有其他机械臂控制端')
        key = (driver, permit, self.generation, _gid(consumers[0]))
        return key, status, q, stamp, bool(writers)

    @staticmethod
    def _idle(status):
        _require(status in (_IDLE+'idle', _IDLE+'at target', _IDLE+'disarmed'),
                 '机械臂未空闲或上次动作需核对')

    def state(self):
        identity = None
        busy = self.phase != 'idle'
        reason = self.message if busy else ''
        if not busy:
            try:
                key, status, _, _, _ = self._preflight()
                self._idle(status)
                identity = key
            except ValueError as error:
                reason = str(error)
            except Exception:
                reason = '机械臂连接信息不可用'
            text = self.cache.state()['arm']['status'] or ''
            busy = text.startswith('mode=hardware ') and any(
                field in text for field in (' moving=1 ', ' armed=1 ', ' controller_busy=1 '))
        if identity != self.identity:
            self.token, self.identity = secrets.token_hex(12), identity
        stop_reason = '' if self.phase in ('link', 'enable', 'move', 'unknown') else (
            '正在等待停止反馈' if self.phase == 'stop' else '本页没有待停止的机械臂指令')
        return dict(reasons={'arm': reason, 'arm_stop': stop_reason}, busy=busy,
                    message=self.message, token=self.token)

    def submit(self, action, fields):
        _require(type(fields) is dict, '机械臂请求无效')
        if action == 'arm_stop' and not fields:
            _require(self.phase in ('link', 'enable', 'move', 'unknown'), '没有可撤销的机械臂指令')
            self._cancel('操作员请求停止')
            return self.message
        _require(action == 'arm' and set(fields) == {'joint', 'delta_deg'}, '机械臂操作无效')
        _require(self.phase == 'idle', '上次机械臂请求尚未处理完毕')
        try:
            key, status, q, _, _ = self._preflight()
            self._idle(status)
            _require(self.identity == key, '机械臂驱动或许可已变化，请重新确认')
            self.step = dict(fields)
            self.origin = list(q)
            self._target(q)
            self.session = key
            self.publisher = self.node.create_publisher(self.JointState, _MOVE, 1)
        except ValueError:
            raise
        except Exception as error:
            raise ValueError('机械臂指令通道未就绪') from error
        self._set('link', '核对机械臂运动通道', 1.)
        return self.message

    def _target(self, q):
        return arm_command(list(map(math.degrees, q)), **self.step)

    def _set(self, phase, message, timeout=0.):
        self.phase, self.message = phase, message
        self.since = self.clock()
        self.deadline = self.since + timeout
        self.token, self.identity = secrets.token_hex(12), None

    def _finish(self, message):
        self._set('idle', message)
        self.future = None
        if self.publisher is not None:
            publisher, self.publisher = self.publisher, None
            self.node.destroy_publisher(publisher)

    def _cancel(self, reason):
        if self.phase == 'link':
            self._finish(reason + '，未申请授权')
            return
        # Never publish a target after cancellation, even if enable replies late.
        self._set('stop', reason + '，正在请求撤销', 2.)
        try:
            _require(self._driver() == self.session[0], '驱动已更换')
            self._services(stop_only=True)
            self.future = self.stop.call_async(self.Stop.Request())
        except Exception:
            self._set('unknown', reason + '，停止未确认，请现场核对')

    def _stopping(self):
        if not self.future.done():
            return
        _require(self.future.result().success, '停止服务未确认')
        status, _, stamp = self._feedback(self.session[0])
        if stamp > self.since and status == _IDLE+'disarmed':
            self._finish('驱动已撤销授权，请现场核实停机')

    def _advance(self):
        key, status, q, stamp, visible = self._preflight()
        _require(key == self.session, '运动通道或许可已变化')
        if self.phase != 'link':
            _require(visible and self.publisher.get_subscription_count() == 1, '运动通道已变化')
        if self.phase == 'move':
            if stamp > self.since and status == _IDLE+'at target' and all(
                    abs(a-b) <= .001 for a, b in zip(q, self.goal, strict=True)):
                self._finish('驱动反馈已到目标关节角')
            elif status != _ARMED and ' moving=1 ' not in status:
                raise ValueError('驱动未确认到位')
            return
        _require(all(abs(a-b) <= .0005 for a, b in zip(q, self.origin, strict=True)),
                 '授权前关节位置变化')
        if self.phase == 'link':
            self._idle(status)
            if not visible or self.publisher.get_subscription_count() != 1:
                return
            self._set('enable', '正在申请单次关节授权', 1.)
            self.future = self.enable.call_async(self.Enable.Request(data=True))
            return
        if not self.future.done():
            return
        if not self.future.result().success:
            self._finish('驱动拒绝单次授权，未发送目标')
            return
        if stamp <= self.since or status != _ARMED:
            return
        fields = self._target(q)
        self.goal = fields['position']
        msg = self.JointState(**fields)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self._set('move', '已提交关节目标，等待驱动反馈', 15.)
        self.publisher.publish(msg)

    def _tick(self):
        if self.phase in ('idle', 'unknown'):
            return
        try:
            _require(self.clock() < self.deadline, '等待机械臂应答超时')
            if self.phase == 'stop':
                self._stopping()
            else:
                self._advance()
        except Exception as error:
            if self.phase == 'stop':
                self._set('unknown', '停止未确认，请现场核对')
            elif self.phase != 'idle':
                self._cancel(str(error) if isinstance(error, ValueError) else '机械臂指令结果未知')
