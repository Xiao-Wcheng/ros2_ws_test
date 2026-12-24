"""Studio client for one existing manual S7 bridge and an independent site interlock.

Never opens an S7 connection, changes a permit, writes a raw bit or retries an
uncertain command. All callbacks and submit() run in the same ROS executor.
"""
import json
import secrets
import time

from manual_protocol import chassis_ack, chassis_commands, chassis_complete

BRIDGE = ('s7_plc_bridge', '/')
SITE = ('site_interlock', '/')
STATUS, BINDING, INTERLOCK = '/plc_status', '/binding/state', '/site/plc_interlock'
READY, BIND, STOP = '/chassis_ready', '/binding/command', '/site/chassis_stop'
SET, MOVE = '/plc/manual_setpoint', '/plc/manual_command'
ACK, COMPLETE, FAULT = '/chassis_command_ack', '/plc_motion_complete', '/plc_motion_fault'
DRIVE_PHASES = ('link', 'ready', 'ack', 'motion', 'settle')
ACTIONS = {'initialize': 4, 'trigger': 1, 'confirm': 2, 'acknowledge': 3}
AUX = {'permit', 'chassis_stopped', 'arm_home', 'arm_at_point', 'tool_clear',
       'gun_safe', 'drive_verified', 'stop_ready'}


def require(value, reason):
    if not value:
        raise ValueError(reason)


def unique(items):
    result = dict(items)
    require(len(items) == len(result), '联锁字段重复')
    return result


def site_sample(data):
    require(type(data) is str and len(data) < 1024, '联锁消息异常')
    msg = json.loads(data, object_pairs_hook=unique)
    require(isinstance(msg, dict) and set(msg) == AUX | {'sample_ns', 'session_id'}
            and all(type(msg[k]) is bool for k in AUX), '联锁字段无效')
    for key in ('sample_ns', 'session_id'):
        n = msg[key]
        require(type(n) is str and n.isascii() and n.isdecimal() and 1 <= len(n) <= 20
                and n[0] != '0' and int(n) < 2**64, '联锁编号或时间无效')
        msg[key] = int(n)
    require(not msg['arm_at_point'] or not (msg['arm_home'] or msg['tool_clear']), '联锁状态冲突')
    return msg


def endpoint(entries, owner):
    require(len(entries) == 1 and (entries[0].node_name, entries[0].node_namespace) == owner,
            'PLC 或现场联锁来源缺失或冲突')
    gid = bytes(entries[0].endpoint_gid)
    require(any(gid), '缺少通信端点标识')
    return gid


class RealPLC:
    def __init__(self, node, cache, *, clock=time.monotonic, wall=time.time_ns, types=None):
        if types is None:
            from std_msgs.msg import String
            from std_srvs.srv import Trigger
            from robot_interfaces.msg import ChassisCommand, BindingState
            from robot_interfaces.srv import Bind
            types = String, Trigger, ChassisCommand, BindingState, Bind
        text, self.Check, self.Command, binding, self.Bind = types
        self.node, self.cache, self.clock, self.wall = node, cache, clock, wall
        self.me = (node.get_name(), node.get_namespace())
        self.data, self.pubs = {}, {}
        self.message, self.phase = '', 'idle'
        self.identity = self.future = self.signature = None
        self.deadline = self.sent = 0
        self.permitted = self.binding_busy = False
        self.generation = 0
        self.last_id = {}
        self.stop_client = node.create_client(self.Check, STOP)
        self.check_client = node.create_client(self.Check, READY)
        self.gun_client = node.create_client(self.Bind, BIND)
        self.inputs = [
            node.create_subscription(binding if key == BINDING else text, key, self._callback(key), 1)
            for key in (STATUS, BINDING, INTERLOCK, ACK, COMPLETE, FAULT)]
        self.timer = node.create_timer(.05, self._tick)

    def _source(self, key):
        return endpoint(self.node.get_publishers_info_by_topic(key), SITE if key == INTERLOCK else BRIDGE)

    def _callback(self, key):
        # Humble delivers only msg. Use depth-one volatile subscriptions and
        # receipt time there, plus the independent site's monotonic sample.
        # If a source timestamp is supplied it must also be recent.
        def receive(msg, info=None):
            try:
                gid = self._source(key)
                stamp = info['source_timestamp'] if info is not None else self.wall()
                limit = 3 if key == STATUS else .55
                age = (self.wall()-stamp)/1e9
                require(stamp > 0 and 0 <= age < limit, '反馈时间无效')
                if key in (ACK, COMPLETE, FAULT):
                    if self.phase in DRIVE_PHASES:
                        self._event(key, msg.data, stamp)
                    return
                now = self.clock()
                previous = self.data.get(key)
                if previous and gid == previous[0]:
                    require(stamp > previous[1], 'PLC 反馈乱序')
                if key == STATUS and msg.data != 'CONNECTED':
                    self.generation += 1
                if key == BINDING:
                    if not msg.feedback_valid:
                        self.generation += 1
                    if msg.mode in ('trigger_only', 'hardware') and msg.feedback_valid:
                        self.binding_busy = msg.phase in (1, 2, 4, 5) or msg.trigger or msg.busy
                if key == INTERLOCK:
                    msg = site_sample(msg.data)
                    require(0 <= now-msg['sample_ns']/1e9 < .3, '现场联锁超时')
                    self.permitted = bool(previous and msg['permit'] and previous[3]['permit']
                                          and previous[0] == gid
                                          and previous[3]['session_id'] == msg['session_id']
                                          and 0 < msg['sample_ns']-previous[3]['sample_ns'] < 300_000_000)
                    if not self.permitted:
                        self.generation += 1
                self.data[key] = (gid, stamp, now-age, msg)
            except Exception:
                self.data.pop(key, None)
                self.generation += 1
                if key == INTERLOCK:
                    self.permitted = False
                if self.phase in DRIVE_PHASES:
                    self._halt('底盘反馈无效，现场核对')
        return receive

    def _get(self, key, limit):
        entry = self.data.get(key)
        reason = {STATUS: '等待外部 S7 手动桥连接', BINDING: '等待真实绑扎状态',
                  INTERLOCK: '等待现场独立许可与停稳反馈'}[key]
        require(entry and 0 <= self.clock()-entry[2] < limit and self._source(key) == entry[0], reason)
        return entry[3]

    def _service(self, name, client, owner):
        require(client.service_is_ready(), '等待现场停车服务' if name == STOP else 'PLC 控制服务未就绪')
        nodes = self.node.get_node_names_and_namespaces()
        require(nodes.count(owner) == nodes.count(self.me) == 1, '控制节点缺失或重名')
        expected = 'robot_interfaces/srv/Bind' if name == BIND else 'std_srvs/srv/Trigger'
        found = False
        for item in set(nodes):
            for path, kinds in self.node.get_service_names_and_types_by_node(*item):
                if path == name:
                    require(item == owner and kinds == [expected], '服务来源冲突')
                    found = True
            if name == BIND and item != self.me:
                for path, _ in self.node.get_client_names_and_types_by_node(*item):
                    require(path != BIND, '已有其他绑扎控制端')
        require(found, '服务来源未知')

    def _preflight(self):
        require(not self.cache.devices.owned('plc'), '当前为直接采样，等待外部 S7 手动控制桥')
        require(self.node.get_parameter('use_sim_time').value is False, '真机需要系统时间')
        require(self._get(STATUS, 3).data == 'CONNECTED', 'PLC 通信异常')
        b = self._get(BINDING, .55)
        require(b.mode in ('trigger_only', 'hardware') and b.feedback_valid and b.session_id
                and b.trigger_only == (b.mode == 'trigger_only'), '需已核验的实机绑扎桥及有效反馈')
        site = self._get(INTERLOCK, .3)
        require(0 <= self.clock()-site['sample_ns']/1e9 < .3 and site['session_id'] == b.session_id
                and self.permitted and site['permit'], '等待本会话持续有效的外部许可')
        require(not any(self.node.count_publishers(t) for t in
                        ('/plc/chassis_command', '/studio/plc_status', '/studio/plc_trigger')),
                '存在自动控制源或其他 PLC 采样进程')
        identity = [self.generation, b.mode, b.session_id]
        for key in (STATUS, BINDING, INTERLOCK, ACK, COMPLETE, FAULT):
            identity.append(self._source(key))
        for key in (SET, MOVE):
            identity.append(endpoint(self.node.get_subscriptions_info_by_topic(key), BRIDGE))
            writers = self.node.get_publishers_info_by_topic(key)
            if key in self.pubs:
                if writers or self.phase != 'link':
                    endpoint(writers, self.me)
                if self.phase != 'link':
                    require(self.pubs[key].get_subscription_count() == 1, '手动桥尚未匹配')
            else:
                require(not writers, '已有其他底盘控制端')
        return tuple(identity), b, site

    def _drive(self, b, s, moving=False):
        require(s['drive_verified'] and s['stop_ready'], '缺少现场行程核验或停车反馈')
        require(s['arm_home'] and s['tool_clear'] and s['gun_safe'], '等待收臂和枪体安全反馈')
        require(moving or s['chassis_stopped'], '等待底盘实测停稳')
        require(not (b.needs_initial_check or b.trigger or b.busy or b.plc_fault or b.arm_at_point)
                and b.phase in (0, 3, 6), '请核对绑扎枪状态')
        self._service(STOP, self.stop_client, SITE)
        self._service(READY, self.check_client, BRIDGE)

    @staticmethod
    def _gun(action, b, s):
        require(s['chassis_stopped'] and s['gun_safe'], '等待底盘停稳与绑扎枪安全反馈')
        require(not b.trigger, '等待 PLC 清零 M62.0')
        if action == 'trigger':
            require(b.ready and not b.needs_initial_check and b.phase in (0, 3, 6)
                    and not (b.plc_fault or b.busy or b.done), '绑扎桥未就绪或上次结果未确认')
            require(s['arm_at_point'], '等待机械臂到位信号')
            require(b.trigger_only or (b.chassis_stopped and b.arm_at_point and b.permit),
                    '绑扎桥联锁未满足')
            require(b.request_id < 2**64-1, '绑扎请求号已用尽')
        else:
            require(s['tool_clear'], '需确认工具离开作业位')
            if action == 'initialize':
                require(b.trigger_only and b.needs_initial_check and b.phase != 4, '无需初始化')
            elif action == 'confirm':
                require(b.trigger_only and b.phase == 5 and b.request_id, '没有待核对的单点结果')
            else:
                require(b.phase == 4 and b.request_id, '没有可核对的故障编号')

    def state(self):
        reasons = dict.fromkeys(('chassis', *ACTIONS), '')
        busy = self.phase != 'idle' or self.binding_busy
        signature = None
        try:
            identity, b, s = self._preflight()
            signature = (identity, b.request_id, b.phase, b.trigger, b.ready, b.needs_initial_check,
                         tuple(s[k] for k in sorted(AUX)))
            require(self.phase == 'idle', self.message or 'PLC 请求尚未结束')
            for action in reasons:
                try:
                    if action == 'chassis':
                        self._drive(b, s)
                    else:
                        self._gun(action, b, s)
                        self._service(BIND, self.gun_client, BRIDGE)
                except ValueError as err:
                    reasons[action] = str(err)
        except Exception as err:
            reasons = dict.fromkeys(reasons, str(err) if isinstance(err, ValueError) else 'PLC 接口未就绪')
        try:
            require(self.phase in DRIVE_PHASES, '没有本页发出的底盘移动')
            self._service(STOP, self.stop_client, SITE)
            reasons['chassis_stop'] = ''
        except Exception:
            reasons['chassis_stop'] = ('没有本页发出的底盘移动' if self.phase not in DRIVE_PHASES
                                       else '现场停车服务不可用')
        key = (signature, self.phase, tuple(reasons.values()))
        if key != self.signature:
            self.token = secrets.token_hex(12)
            self.signature = key
        return dict(reasons=reasons, busy=bool(busy), message=self.message, token=self.token)

    def submit(self, action, fields):
        require(isinstance(fields, dict) and action in ('chassis', 'chassis_stop', *ACTIONS),
                'PLC 请求参数无效')
        if action == 'chassis_stop':
            require(not fields and self.phase in DRIVE_PHASES, '没有本页发出的底盘移动或已请求停车')
            try:
                self._service(STOP, self.stop_client, SITE)
            except Exception as exc:
                raise ValueError('现场停车服务不可用') from exc
            self._halt('已请求现场停车')
            return self.message
        if action == 'chassis':
            require(set(fields) == {'direction', 'amount', 'speed'}, '底盘参数无效')
            commands = chassis_commands(**fields)
        else:
            require(set(fields) == {'operator_confirmed'} and fields['operator_confirmed'] is True,
                    '请人工核对本次枪操作')
        reason = self.state()['reasons'][action]
        require(not reason, reason)
        try:
            self.identity, b, site = self._preflight()
            self.sent = self.wall()
            self.deadline = self.clock() + 1.
            if action == 'chassis':
                self._drive(b, site)
                self.phase = 'link'
                self.binding_id = b.request_id
                self.direction, self.commands = fields['direction'], commands
                self.index = 0
                # Claim channels only for this step. Match the bridge before
                # making a readiness request; never publish a discovery probe.
                for key in (MOVE, SET):
                    self.pubs[key] = self.node.create_publisher(self.Command, key, 1)
                self.message = '正在核对底盘桥空闲状态'
            else:
                self._gun(action, b, site)
                self._service(BIND, self.gun_client, BRIDGE)
                number = b.request_id
                if action == 'initialize':
                    number = 0
                elif action == 'trigger':
                    number = max(self.last_id.get(b.session_id, 0), number) + 1
                    require(number < 2**64, '绑扎请求号已用尽')
                    self.last_id[b.session_id] = number
                req = self.Bind.Request(target=b.mode, session_id=b.session_id,
                                        request_id=number, operation=ACTIONS[action],
                                        operator_confirmed=fields['operator_confirmed'])
                self.phase = 'gun'
                self.operation, self.number = action, number
                self._fresh_before_output(site)
                self.future = self.gun_client.call_async(req)
                self.message = '等待绑扎桥应答和本次状态'
        except Exception as exc:
            self._fail('PLC 请求未确认，禁止重发，请现场核对')
            raise ValueError(self.message) from exc
        return self.message

    def _finish(self, message, phase='idle'):
        self.message, self.phase, self.future = message, phase, None
        for pub in self.pubs.values():
            self.node.destroy_publisher(pub)
        self.pubs.clear()

    def _halt(self, reason):
        # STOP is an independent field controller, not a bridge bit, and not
        # a software assertion that the chassis stopped. Uncertain steps latch.
        self._finish(reason, 'fault')
        try:
            self._service(STOP, self.stop_client, SITE)
            self.sent, self.after = self.wall(), self.clock()
            self.deadline = self.after+2.
            self.future = self.stop_client.call_async(self.Check.Request())
            self.phase = 'stopping'
            self.message += '。等待现场停稳反馈'
        except Exception:
            self.message += '。未确认停车，请现场处理'

    def _fail(self, reason):
        if self.phase in ('motion', 'settle') or (self.phase == 'ack' and self.index == 2):
            self._halt(reason)
        else:
            self._finish(reason, 'fault')

    def _advance(self):
        identity, b, site = self._preflight()
        require(identity == self.identity and b.request_id == self.binding_id, '控制来源或会话已变化')
        require(self.clock() < self.deadline, '底盘应答或动作超时')
        moving = self.phase in ('motion', 'settle') or (self.phase == 'ack' and self.index == 2)
        self._drive(b, site, moving=moving)
        return b, site

    def _fresh_before_output(self, site):
        # Discovery calls can stall while the executor cannot take a newer sample.
        require(0 <= self.clock()-site['sample_ns']/1e9 < .3 and self.clock() < self.deadline,
                '指令下发前联锁或时限已失效')
        self._get(STATUS, 3)
        self._get(BINDING, .55)

    def _send(self):
        _, site = self._advance()
        self._fresh_before_output(site)
        cmd = self.commands[self.index]
        self.phase = 'ack'
        self.sent, self.deadline = self.wall(), self.clock()+1.
        self.pubs[MOVE if self.index == 2 else SET].publish(self.Command(**cmd))
        self.message = '等待' + ('步距', '速度', '动作')[self.index] + '写入应答'

    def _event(self, topic, text, stamp):
        require(stamp > self.sent, '收到旧底盘事件')
        self._advance()
        if topic == ACK:
            require(self.phase == 'ack' and chassis_ack(self.commands[self.index], text),
                    '底盘应答拒绝或顺序异常')
            if self.index < 2:
                self.index += 1
                self._send()
            else:
                self.phase, self.sent = 'motion', stamp
                distance = self.commands[0]['value'] * (150 if self.direction in ('left', 'right') else 1)
                self.deadline = self.clock() + 10 + distance/self.commands[1]['value']
                self.message = '动作写入已应答，等待对应轴完成'
        else:
            require(topic == COMPLETE and self.phase == 'motion' and chassis_complete(self.direction, text),
                    '底盘故障或轴完成事件不符')
            self.phase, self.sent = 'settle', stamp
            self.after = self.clock()
            self.deadline = self.after + 2
            self.message = '底盘桥报告完成，等待新的现场停稳反馈'

    def _gun_update(self):
        identity, b, _ = self._preflight()
        require(identity == self.identity, '绑扎会话失效，请核对实际结果')
        self._service(BIND, self.gun_client, BRIDGE)
        if self.phase == 'gun':
            if not self.future.done():
                return
            if not self.future.result().accepted:
                self._finish('绑扎服务拒绝，请核对本次状态')
                return
            self.phase = 'gun_state'
        if self.data[BINDING][1] <= self.sent:
            return
        if self.operation == 'initialize':
            if not b.needs_initial_check and b.phase != 4:
                self._finish('绑扎桥初始化已核对')
        elif b.request_id == self.number:
            if self.operation == 'acknowledge' and b.phase == 0:
                self._finish('绑扎桥故障已核对，请确认后续状态')
            elif b.phase == 4:
                self._finish('绑扎桥故障，请核对实际动作和故障编号')
            elif self.operation == 'confirm' and b.phase == 6:
                self._finish('已记录人工核对')
            elif self.operation == 'trigger':
                if b.trigger_only and b.phase == 5:
                    self._finish('触发请求已受理，待人工核对，清零不代表完成')
                elif not b.trigger_only and b.phase == 3:
                    self._finish('绑扎桥已报告本次忙与完成反馈')
                elif not b.trigger_only and b.phase in (1, 2) and self.phase != 'cycle':
                    self.phase, self.deadline = 'cycle', self.clock()+300
                    self.message = '绑扎桥已受理，等待现场完成信号'

    def _tick(self):
        if self.phase in ('idle', 'fault'):
            return
        try:
            require(self.clock() < self.deadline, '等待现场应答超时')
            if self.phase == 'stopping':
                if self.future.done():
                    require(self.future.result().success, '停车请求未受理')
                    s = self._get(INTERLOCK, .3)
                    if (self.data[INTERLOCK][1] > self.sent and s['sample_ns']/1e9 > self.after
                            and self.identity and s['session_id'] == self.identity[2]
                            and self.identity[5] == self.data[INTERLOCK][0] and s['chassis_stopped']):
                        self._finish('现场报告停稳，原动作已锁定，请现场核对', 'fault')
            elif self.phase in ('gun', 'gun_state', 'cycle'):
                self._gun_update()
            else:
                _, site = self._advance()
                if self.phase == 'link':
                    if not all(self.pubs[k].get_subscription_count() == 1
                               and self.node.count_publishers(k) == 1 for k in (SET, MOVE)):
                        return
                    self.phase = 'ready'
                    self.future = self.check_client.call_async(self.Check.Request())
                if self.phase == 'ready' and self.future.done():
                    require(self.future.result().success, '底盘桥拒绝本步')
                    self._send()
                elif self.phase == 'settle' and site['chassis_stopped'] and site['sample_ns']/1e9 > self.after:
                    self._finish('已核对本次轴完成和停稳反馈')
        except Exception as exc:
            detail = str(exc) if isinstance(exc, ValueError) else 'PLC 接口异常'
            self._fail(detail + '，请现场核对，禁止自动重发')
