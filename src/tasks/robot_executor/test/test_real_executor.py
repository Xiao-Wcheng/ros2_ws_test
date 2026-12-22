"""Exercise the real executor's PLC sequencing with deterministic ROS messages."""

import importlib.util
import math
from pathlib import Path
import sys
import types

import pytest


NS = types.SimpleNamespace


def stamp(seconds):
    ns = round(seconds * 1e9)
    return NS(sec=ns // 10**9, nanosec=ns % 10**9)


def header(frame='odom', seconds=100.):
    return NS(frame_id=frame, stamp=stamp(seconds))


class Message:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


class TransformMessage:
    def __init__(self):
        self.transform = NS(translation=NS(x=0., y=0., z=0.))


class PoseMessage:
    def __init__(self):
        self.header = header()
        self.pose = NS(position=NS(x=0., y=0., z=0.),
                       orientation=NS(x=0., y=0., z=0., w=1.))


class OdomMessage:
    def __init__(self):
        self.header = header()
        self.pose = NS(pose=PoseMessage().pose, covariance=[0.] * 36)
        self.twist = NS(covariance=[0.] * 36)


class PathMessage:
    def __init__(self):
        self.header, self.poses = header(), []


class PolygonMessage:
    def __init__(self):
        self.header, self.polygon = header(), NS(points=[])


class Future:
    def __init__(self):
        self.callbacks = []
        self.value = None

    def add_done_callback(self, callback):
        self.callbacks.append(callback)

    def result(self):
        return self.value

    def finish(self, success=True):
        self.value = NS(success=success, message='PLC ready' if success else 'PLC unavailable')
        for callback in self.callbacks:
            callback(self)


class Client:
    def __init__(self, service):
        self.service = service
        self.futures = []

    def service_is_ready(self):
        return True

    def call_async(self, _request):
        future = Future()
        self.futures.append(future)
        return future


class FakeNode:
    def __init__(self, _name):
        self.parameters, self.logs = {}, []
        self.subscriptions = {}
        self.ros_now = 100.

    def declare_parameter(self, name, value):
        self.parameters[name] = value

    def get_parameter(self, name):
        return NS(value=self.parameters[name])

    def create_publisher(self, _kind, topic, _qos):
        messages = []
        return NS(topic=topic, messages=messages, publish=messages.append)

    def create_subscription(self, _kind, topic, callback, _qos):
        self.subscriptions[topic] = callback

    def create_service(self, *args):
        return args

    def create_timer(self, *args):
        return args

    def create_client(self, _kind, service):
        return Client(service)

    def get_clock(self):
        return NS(now=lambda: NS(nanoseconds=round(self.ros_now * 1e9),
                                 to_msg=lambda: stamp(self.ros_now)))

    def get_logger(self):
        return NS(info=self.logs.append, warning=self.logs.append)


@pytest.fixture
def runtime(monkeypatch):
    package = Path(__file__).resolve().parents[1]
    monkeypatch.syspath_prepend(str(package))
    monkeypatch.syspath_prepend(str(package.parents[1] / 'navigation' / 'robot_navigation'))
    monkeypatch.syspath_prepend(str(package.parent / 'rebar_coverage'))
    stubs = {
        'rclpy': {}, 'rclpy.node': {'Node': FakeNode},
        'rclpy.qos': {'QoSProfile': lambda **kwargs: kwargs,
                      'DurabilityPolicy': NS(TRANSIENT_LOCAL=1),
                      'qos_profile_sensor_data': object()},
        'robot_interfaces': {}, 'robot_interfaces.msg': {'ChassisCommand': Message},
        'geometry_msgs': {}, 'geometry_msgs.msg': {
            'Point32': Message, 'PolygonStamped': PolygonMessage, 'PoseStamped': PoseMessage,
            'TransformStamped': TransformMessage},
        'tf2_ros': {'TransformBroadcaster': lambda node: NS(sendTransform=lambda tf: None)},
        'nav_msgs': {}, 'nav_msgs.msg': {'Odometry': OdomMessage, 'Path': PathMessage},
        'sensor_msgs': {}, 'sensor_msgs.msg': {'LaserScan': object},
        'std_msgs': {}, 'std_msgs.msg': {'String': Message},
        'std_srvs': {}, 'std_srvs.srv': {'Trigger': NS(Request=Message)},
    }
    for name, attrs in stubs.items():
        module = types.ModuleType(name)
        module.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    spec = importlib.util.spec_from_file_location(
        '_real_executor_test', package / 'robot_executor/real_executor_node.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    clock = NS(now=99.5)
    monkeypatch.setattr(module, 'time', NS(monotonic=lambda: clock.now))
    node = module.StationaryScanExecutor()
    node.test_clock = clock
    refresh(node)
    refresh(node, .5)
    return node


def refresh(node, advance=0., y=0., **motion):
    node.test_clock.now += advance
    node.ros_now = node.test_clock.now
    node.scan_callback(NS(header=header('laser_link', node.ros_now),
                         angle_min=-math.pi, angle_increment=math.pi / 180.,
                         range_min=0.1, range_max=10., ranges=[5.] * 361))
    lidar_odom(node, 0., y, **motion)


def lidar_odom(node, x, y, *, vx=0., vy=0., yaw=0., wz=0., at=None):
    node.lidar_odom_callback(NS(
        header=header('odom_lidar', node.ros_now if at is None else at), child_frame_id='base_footprint',
        pose=NS(pose=NS(position=NS(x=x, y=y, z=0.),
                        orientation=NS(x=0., y=0., z=math.sin(yaw/2.), w=math.cos(yaw/2.)))),
        twist=NS(twist=NS(linear=NS(x=vx, y=vy, z=0.), angular=NS(x=0., y=0., z=wz)))))


def start(node):
    response = node.start_callback(None, NS())
    assert response.success
    node.ready_client.futures[-1].finish()
    assert node.state == 'READY'


def ack(node, cmd, ok=True, request_id=None):
    if request_id is None:
        request_id = node.command_pub.messages[-1].request_id
    node.ack_callback(Message(data=f'cmd={cmd};ok={int(ok)};id={request_id}'))


def complete(node, axis='longitudinal', request_id=None):
    if request_id is None:
        request_id = node.command_pub.messages[-1].request_id
    node.complete_callback(Message(data=f'{axis};id={request_id}'))


def published(node):
    return [(msg.cmd, msg.value) for msg in node.command_pub.messages]


def dispatch(node):
    start(node)
    node.tick()  # prepare, no PLC write
    node.tick()  # distance
    ack(node, 12)
    node.tick()  # speed
    ack(node, 14)
    node.tick()  # motion trigger
    assert node.awaiting == 10 and node.motion_sent


def finish_segment(node):
    refresh(node, advance=0.1, y=node.segment.target_y_m)
    complete(node)
    refresh(node, advance=0.1, y=node.segment.target_y_m)
    node.tick()
    refresh(node, advance=0.5, y=node.segment.target_y_m)
    node.tick()


def test_scan_only_display_uses_nominal_pose_and_discards_future_scans(runtime):
    runtime.cfg['stationary_scan_mode'] = True
    for _ in range(3):
        refresh(runtime, .25)
    runtime.tick()
    assert runtime.stationary()
    assert runtime.odom_pub.messages[-1].pose.covariance[0] == 1e6
    assert len(runtime.stationary_scan_pub.messages) == 1
    runtime.scan_callback(NS(header=header('laser_link', 10000.)))
    assert not runtime.stationary()
    assert published(runtime) == []


def test_startup_never_sends_motion(runtime):
    runtime.tick()
    assert published(runtime) == []


def test_startup_checks_raw_planar_speed_even_when_published_axis_is_locked(runtime):
    refresh(runtime, .1, vx=.015, vy=-.015)
    v = runtime.odom_pub.messages[-1].twist.twist.linear
    assert (v.x, v.y) == (0., 0.)
    assert not runtime.start_callback(None, NS()).success
    assert runtime.state == 'IDLE'
    assert published(runtime) == []


@pytest.mark.parametrize('bad', [
    {'vx': math.nan}, {'vy': math.inf}, {'wz': -math.inf}, {'yaw': math.nan},
])
def test_invalid_raw_feedback_blocks_use_of_previous_stationary_sample(runtime, bad):
    refresh(runtime, .1, **bad)
    assert len(runtime.odom_pub.messages) == 2
    assert not runtime.start_callback(None, NS()).success
    refresh(runtime, .1)
    assert not runtime.start_callback(None, NS()).success
    refresh(runtime, .5)
    start(runtime)


def test_raw_yaw_uses_wrapped_task_anchor_and_preserves_locked_route(runtime):
    refresh(runtime, .1, yaw=math.pi-.02)
    start(runtime)
    refresh(runtime, .1, yaw=-math.pi+.02)
    runtime.verify_pose((0., 0.))
    end = runtime.route_pub.messages[-1].poses[-1].pose.position
    assert (end.x, end.y) == pytest.approx((0., 1.5))
    refresh(runtime, .1, yaw=-math.pi+.12)
    assert runtime.odom_pub.messages[-1].pose.pose.orientation.w == 1.
    runtime.tick()
    assert runtime.state == 'BLOCKED'
    assert published(runtime) == []


@pytest.mark.parametrize('motion', [{'vx': .03}, {'yaw': .15}, {'yaw': .04, 'wz': .4}])
def test_changed_feedback_after_register_acks_withholds_trigger(runtime, motion):
    start(runtime)
    runtime.tick()
    for command in (12, 14):
        runtime.tick()
        ack(runtime, command)
    refresh(runtime, .1, **motion)
    runtime.tick()
    assert runtime.state == 'BLOCKED'
    assert published(runtime) == [(12, 1500.), (14, 50.)]
    refresh(runtime, .1)
    runtime.tick()
    assert published(runtime) == [(12, 1500.), (14, 50.)]
    refresh(runtime, .5)
    runtime.tick()
    assert published(runtime) == [(12, 1500.), (14, 50.), (10, 0.)]


def test_rotating_chassis_cannot_start_until_multiple_fresh_quiet_samples(runtime):
    refresh(runtime, .1, wz=.4)
    assert not runtime.start_callback(None, NS()).success
    refresh(runtime, .1)
    assert not runtime.start_callback(None, NS()).success
    refresh(runtime, .5)
    start(runtime)


@pytest.mark.parametrize('source', ['scan', 'odom'])
def test_clock_outlier_does_not_poison_future_sensor_samples(runtime, source):
    if source == 'scan':
        runtime.scan_callback(NS(header=header('laser_link', 10000.)))
    else:
        lidar_odom(runtime, 0., 0., at=10000.)
    assert not runtime.start_callback(None, NS()).success
    refresh(runtime, .1)
    refresh(runtime, .5)
    start(runtime)


def test_bad_newer_odometry_rejects_late_sample_without_resetting_travel(runtime):
    dispatch(runtime)
    ack(runtime, 10)
    refresh(runtime, .2, y=.2, vx=math.nan)
    lidar_odom(runtime, 0., .1, at=100.1)
    assert runtime.odom is None
    refresh(runtime, .1, y=.3)
    assert runtime.axis_odom.position == pytest.approx((0., .3))
    assert runtime.state == 'MOVING'


def test_missing_scan_returns_cannot_finish_last_segment(runtime):
    dispatch(runtime)
    ack(runtime, 10)
    refresh(runtime, .1, y=1.5)
    complete(runtime)
    for _ in range(2):
        refresh(runtime, .5, y=1.5)
        runtime.scan.ranges = [math.nan] * 361
        runtime.tick()
    assert runtime.state == 'SETTLING'
    assert not runtime.controller.completed
    for _ in range(2):
        refresh(runtime, .5, y=1.5)
        runtime.tick()
    assert runtime.state == 'COMPLETED'


def test_settling_needs_multiple_samples_and_restarts_on_cross_axis_motion(runtime):
    dispatch(runtime)
    ack(runtime, 10)
    refresh(runtime, .1, y=1.5)
    complete(runtime)
    refresh(runtime, .1, y=1.5)
    runtime.tick()
    # Repeated timer ticks on a single quiet sample cannot certify a stop.
    runtime.test_clock.now += .5
    runtime.ros_now = runtime.test_clock.now
    runtime.tick()
    assert runtime.state == 'SETTLING'
    # A moving sample between timer ticks must break the quiet interval too.
    refresh(runtime, .05, y=1.5, vx=.03)
    refresh(runtime, .05, y=1.5)
    runtime.tick()
    assert runtime.state == 'SETTLING'
    assert runtime.controller.position == (0., 0.)
    refresh(runtime, .5, y=1.5)
    runtime.tick()
    assert runtime.state == 'COMPLETED'
    assert runtime.controller.position == pytest.approx((0., 1.5))


def test_pause_and_cancel_while_idle_do_not_poison_the_next_start(runtime):
    node = runtime
    assert not node.pause_callback(None, NS()).success
    assert not node.stop_callback(None, NS()).success
    start(node)
    assert not node.pause_requested and not node.cancel_requested


def test_each_parameter_ack_is_required_before_motion_trigger(runtime):
    node = runtime
    start(node)
    node.tick()
    assert published(node) == []
    node.tick()
    node.tick()
    assert published(node) == [(12, 1500.)]
    ack(node, 12)
    node.tick()
    node.tick()
    assert published(node) == [(12, 1500.), (14, 50.)]
    ack(node, 14)
    node.tick()
    assert published(node) == [(12, 1500.), (14, 50.), (10, 0.)]


def test_completion_before_motion_ack_waits_for_both(runtime):
    node = runtime
    dispatch(node)
    complete(node)
    assert node.state == 'SENDING'
    assert node.controller.position == (0., 0.)
    node.tick()
    assert len(published(node)) == 3
    ack(node, 10)
    assert node.state == 'SETTLING'
    assert node.controller.position == (0., 0.)


def test_completion_before_motion_trigger_is_ignored(runtime):
    node = runtime
    start(node)
    node.tick()
    node.tick()
    complete(node)
    assert not node.motion_complete
    assert node.controller.position == (0., 0.)


def test_rejected_parameter_never_reaches_trigger(runtime):
    node = runtime
    start(node)
    node.tick()
    node.tick()
    ack(node, 12, ok=False)
    ack(node, 12)
    node.tick()
    assert node.state == 'ERROR'
    assert published(node) == [(12, 1500.)]


def test_parameter_ack_timeout_does_not_retry_even_with_late_ack(runtime):
    node = runtime
    start(node)
    node.tick()
    node.tick()
    refresh(node, advance=4.)
    node.tick()
    ack(node, 12)
    node.tick()
    assert node.state == 'ERROR'
    assert published(node) == [(12, 1500.)]


def test_motion_timeout_never_retries_or_sends_cmd7(runtime):
    node = runtime
    dispatch(node)
    ack(node, 10)
    refresh(node, advance=node.segment.distance_m / node.segment.speed_m_s
            + node.cfg['motion_timeout_s'] + 1.)
    node.tick()
    complete(node)
    node.tick()
    assert node.state == 'ERROR'
    assert [cmd for cmd, _ in published(node)] == [12, 14, 10]
    assert node.controller.position == (0., 0.)


def test_motion_deadline_includes_travel_time_plus_fixed_margin(runtime):
    node = runtime
    dispatch(node)
    sent_at = node.test_clock.now
    ack(node, 10)
    travel = node.segment.distance_m / node.segment.speed_m_s
    assert travel == pytest.approx(30.)
    assert node.deadline == pytest.approx(sent_at + travel + node.cfg['motion_timeout_s'])
    refresh(node, advance=travel + 1.)
    node.tick()
    assert node.state == 'MOVING'
    assert node.controller.position == (0., 0.)
    assert [cmd for cmd, _ in published(node)] == [12, 14, 10]


def test_wrong_completion_axis_is_a_fault(runtime):
    node = runtime
    dispatch(node)
    ack(node, 10)
    complete(node, 'horizontal')
    assert node.state == 'ERROR'
    assert node.controller.position == (0., 0.)


def test_wrong_command_ack_does_not_release_the_pending_command(runtime):
    node = runtime
    start(node)
    node.tick()
    node.tick()
    ack(node, 14)
    node.tick()
    assert node.state == 'ERROR'
    assert published(node) == [(12, 1500.)]


def test_completed_segment_does_not_advance_on_pre_completion_sensor_messages(runtime):
    node = runtime
    dispatch(node)
    ack(node, 10)
    complete(node)
    node.test_clock.now += 0.5
    node.ros_now += 0.5
    node.tick()
    assert node.state == 'SETTLING'
    assert node.controller.position == (0., 0.)
    assert len(published(node)) == 3


def test_scan_loss_during_motion_forbids_following_segment_without_fake_stop(runtime):
    node = runtime
    dispatch(node)
    ack(node, 10)
    node.test_clock.now += 1.1
    node.ros_now += 1.1
    node.tick()
    assert node.state == 'MOVING'  # An issued PLC segment cannot be interrupted.
    complete(node)
    node.tick()
    assert node.state == 'SETTLING'
    node.test_clock.now += node.cfg['settle_timeout_s'] + 0.1
    node.tick()
    assert node.state == 'ERROR'
    assert [cmd for cmd, _ in published(node)] == [12, 14, 10]
    assert node.controller.position == (0., 0.)


def test_pause_during_parameter_ack_withholds_trigger_and_rechecks_on_resume(runtime):
    node = runtime
    start(node)
    node.tick()
    node.tick()
    node.pause_callback(None, NS())
    node.tick()
    assert node.state == 'SENDING'
    ack(node, 12)
    node.tick()
    assert node.state == 'PAUSED'
    assert published(node) == [(12, 1500.)]
    assert node.resume_callback(None, NS()).success
    node.tick()
    node.tick()
    assert published(node) == [(12, 1500.), (12, 1500.)]


@pytest.mark.parametrize('cancel', [False, True])
def test_pause_or_cancel_in_motion_waits_for_plc_and_new_sensors(runtime, cancel):
    node = runtime
    dispatch(node)
    ack(node, 10)
    callback = node.stop_callback if cancel else node.pause_callback
    callback(None, NS())
    node.tick()
    assert node.state == 'MOVING'
    assert node.controller.position == (0., 0.)
    finish_segment(node)
    assert node.state == ('CANCELLED' if cancel else 'PAUSED')
    assert node.controller.position == pytest.approx((0., 1.5))
    assert [cmd for cmd, _ in published(node)] == [12, 14, 10]
    assert node.resume_callback(None, NS()).success is (not cancel)


def test_plc_fault_never_advances_or_restarts_motion(runtime):
    node = runtime
    dispatch(node)
    node.fault_callback(Message(data='Connection lost'))
    ack(node, 10)
    complete(node)
    node.tick()
    assert node.state == 'ERROR'
    assert not node.start_callback(None, NS()).success
    assert not node.resume_callback(None, NS()).success
    assert node.controller.position == (0., 0.)


def test_old_ready_future_cannot_start_a_new_attempt(runtime):
    node = runtime
    assert node.start_callback(None, NS()).success
    first = node.ready_client.futures[-1]
    refresh(node, advance=4.)
    node.tick()
    assert node.state == 'IDLE'
    assert not node.start_callback(None, NS()).success
    refresh(node, .5)
    assert node.start_callback(None, NS()).success
    second = node.ready_client.futures[-1]
    first.finish()
    assert node.state == 'CHECKING'
    assert node.controller is None
    assert published(node) == []
    second.finish(success=False)
    assert node.state == 'IDLE'
    assert published(node) == []


def raycast_scene(node, position, box=None, advance=0.05):
    """Cast from the real mount toward an opaque box and a fixed 5 m wall."""
    node.test_clock.now += advance
    node.ros_now = node.test_clock.now
    x, y = position
    laser_x = x + node.cfg['laser_x_m']
    laser_y = y + node.cfg['laser_y_m']
    rectangles = [] if box is None else [box]
    ranges = []
    increment = math.pi / 720.0
    for index in range(1440):
        angle = -math.pi + index * increment + node.cfg['laser_yaw_rad']
        dx, dy = math.cos(angle), math.sin(angle)
        # Circular wall centered at the route origin. Its returns stay inside
        # the X2's 8 m limit everywhere on this task; a +/-5 m square instead
        # creates out-of-range diagonal returns at the route's far end.
        projection = laser_x * dx + laser_y * dy
        hits = [-projection + math.sqrt(
            projection**2 - (laser_x**2 + laser_y**2 - 5.0**2))]
        for xmin, xmax, ymin, ymax in rectangles:
            if abs(dx) > 1e-10:
                for edge in (xmin, xmax):
                    distance = (edge - laser_x) / dx
                    hit_y = laser_y + distance * dy
                    if distance > 0 and ymin <= hit_y <= ymax:
                        hits.append(distance)
            if abs(dy) > 1e-10:
                for edge in (ymin, ymax):
                    distance = (edge - laser_y) / dy
                    hit_x = laser_x + distance * dx
                    if distance > 0 and xmin <= hit_x <= xmax:
                        hits.append(distance)
        ranges.append(min(hits))
    node.scan_callback(NS(header=header('laser_link', node.ros_now),
                         angle_min=-math.pi, angle_increment=increment,
                         range_min=0.12, range_max=8., ranges=ranges))
    lidar_odom(node, x, y)


def drive_complete_route(node, length, box=None):
    """Run real callbacks through every register ACK, trigger and PLC finish."""
    node.cfg['length_m'] = length
    position = (0., 0.)
    raycast_scene(node, position, box)
    start(node)
    handled = 0
    directions = []
    node.test_segments = []
    for _ in range(1600):
        raycast_scene(node, position, box)
        node.tick()
        detail = (f'position={position}, state={node.state}, reason={node.reason}, '
                  f'phase={node.controller.phase}, '
                  f'blocked={node.blocked_directions(node.scan_points())}')
        assert node.state not in ('ERROR', 'BLOCKED'), detail
        if node.state == 'COMPLETED':
            assert node.controller.completed
            assert node.controller.position == pytest.approx((0., length))
            assert position == pytest.approx((0., length))
            assert all(cmd != 7 for cmd, _ in published(node))
            return directions
        messages = node.command_pub.messages[handled:]
        handled = len(node.command_pub.messages)
        for msg in messages:
            if msg.cmd not in (8, 9, 10, 11):
                ack(node, msg.cmd)
                continue
            segment = node.segment
            target = (segment.target_x_m, segment.target_y_m)
            # Exact swept AABB for the entire axis-aligned body, independent
            # of visible laser points and of the planner's collision helper.
            if box is not None:
                sweep = (min(position[0], target[0]) + node.body.x_min,
                         max(position[0], target[0]) + node.body.x_max,
                         min(position[1], target[1]) + node.body.y_min,
                         max(position[1], target[1]) + node.body.y_max)
                intersects = (sweep[0] < box[1] and sweep[1] > box[0]
                              and sweep[2] < box[3] and sweep[3] > box[2])
                assert not intersects, f'Body sweep {sweep} crosses solid box {box}'
            directions.append(segment.direction)
            node.test_segments.append(NS(direction=segment.direction,
                distance=segment.distance_m, rebar_count=segment.rebar_count,
                phase=node.controller.phase, target=target))
            expected_commands = ([13, 15, msg.cmd] if segment.direction.endswith('X')
                                 else [12, 14, msg.cmd])
            assert [m.cmd for m in node.command_pub.messages[-3:]] == expected_commands
            if segment.direction.endswith('X'):
                count = round(segment.distance_m / node.cfg['rebar_pitch_m'])
                assert count >= 1
                assert segment.distance_m == pytest.approx(count * node.cfg['rebar_pitch_m'])
                assert node.command_pub.messages[-3].value == float(count)
            else:
                assert node.command_pub.messages[-3].value == pytest.approx(segment.distance_m * 1000.)
            ack(node, msg.cmd)
            assert node.state == 'MOVING'
            position = target
            raycast_scene(node, position, box,
                          advance=segment.distance_m / segment.speed_m_s + 0.2)
            # Reaching the commanded pose cannot substitute for PLC feedback,
            # and a long whole-line move must not hit a fixed 30 s timeout.
            previous_position = node.controller.position
            node.tick()
            assert node.state == 'MOVING', node.reason
            assert node.controller.position == previous_position
            axis = 'horizontal' if segment.direction.endswith('X') else 'longitudinal'
            complete(node, axis)
            assert node.state == 'SETTLING'
    pytest.fail(f'Route did not finish: {detail}')


def test_real_node_completes_empty_20cm_route(runtime):
    directions = drive_complete_route(runtime, length=0.20)
    assert directions == ['+Y']
    assert published(runtime) == [(12, 200.), (14, 50.), (10, 0.)]


def test_real_node_completes_empty_1p5m_route_in_one_command(runtime):
    directions = drive_complete_route(runtime, length=1.50)
    assert directions == ['+Y']
    assert published(runtime) == [(12, 1500.), (14, 50.), (10, 0.)]


def test_real_node_raycast_box_bypass_returns_to_original_line_at_1p5m(runtime):
    runtime.cfg['max_lateral_offset_m'] = 1.2
    directions = drive_complete_route(runtime, length=1.50,
                                      box=(-0.10, 0.10, 0.75, 0.95))
    assert '+X' in directions and '-X' in directions
    first_lateral = next(s for s in runtime.test_segments if s.direction.endswith('X'))
    assert first_lateral.direction == '+X'
    expected_roots = math.ceil((0.10 - runtime.body.x_min + runtime.cfg['clearance_m'])
                               / runtime.cfg['rebar_pitch_m'])
    assert expected_roots == 4
    assert first_lateral.rebar_count == expected_roots
    assert first_lateral.distance == pytest.approx(0.60)


def test_lateral_batch_waits_for_completion_and_new_scan_then_adds_only_one_rebar(runtime):
    node = runtime
    node.cfg.update(max_lateral_offset_m=1.2, positive_x_command=8, negative_x_command=9)
    original_box = (-0.10, 0.10, 0.75, 0.95)
    raycast_scene(node, (0., 0.), original_box)
    start(node)
    node.tick()
    assert node.segment.direction == '+X'
    assert node.segment.distance_m == pytest.approx(0.60)
    assert node.segment.rebar_count == 4
    for cmd in (13, 15, 8):
        node.tick()
        assert node.awaiting == cmd
        ack(node, cmd)
    assert published(node) == [(13, 4.), (15, 25.), (8, 0.)]
    assert node.state == 'MOVING'

    # Arriving at the target, even with new sensor data, is not PLC completion.
    position = (0.60, 0.)
    raycast_scene(node, position, original_box, advance=24.)
    node.tick()
    assert node.state == 'MOVING'
    assert node.controller.position == (0., 0.)
    assert len(published(node)) == 3
    complete(node, 'horizontal')
    node.test_clock.now += 0.2
    node.ros_now += 0.2
    node.tick()
    assert node.state == 'SETTLING'
    assert len(published(node)) == 3

    # The fresh viewpoint reveals a wider box edge than the original scan.
    # Its complete forward sweep needs 0.15 m more lateral clearance.
    wider_box = (-0.10, 0.30, 0.75, 0.95)
    raycast_scene(node, position, wider_box)
    node.tick()
    assert node.state == 'SETTLING'
    assert len(published(node)) == 3
    raycast_scene(node, position, wider_box, advance=0.5)
    node.tick()
    assert node.controller.position == pytest.approx(position)
    assert node.state == 'SENDING', node.reason
    assert node.segment.direction == '+X'
    assert node.segment.distance_m == pytest.approx(0.15)
    assert node.segment.rebar_count == 1
    assert len(published(node)) == 3
    for cmd in (13, 15, 8):
        node.tick()
        assert node.awaiting == cmd
        ack(node, cmd)
    assert published(node)[3:] == [(13, 1.), (15, 25.), (8, 0.)]


def test_real_commands_have_isolated_topic_and_increasing_request_ids(runtime):
    dispatch(runtime)
    assert runtime.command_pub.topic == '/plc/chassis_command'
    ids = [msg.request_id for msg in runtime.command_pub.messages]
    assert 0 < ids[0] < ids[1] < ids[2] < 2**64


def test_real_executor_uses_bridge_and_display_interfaces(runtime):
    assert runtime.ready_client.service == '/chassis_ready'
    assert runtime.subscriptions['/chassis_command_ack'] == runtime.ack_callback
    assert runtime.subscriptions['/plc_motion_complete'] == runtime.complete_callback
    assert runtime.subscriptions['/plc_motion_fault'] == runtime.fault_callback
    assert runtime.body_outline_pub.topic == '/robot_navigation/body_footprint'
    assert runtime.body_pub.topic == '/robot_navigation/footprint'


def test_untagged_stale_or_malformed_ack_does_not_advance(runtime):
    node = runtime
    start(node)
    node.tick()
    node.tick()
    first = node.command_pub.messages[-1].request_id
    for data in ('cmd=12;ok=1', 'cmd=12;ok=1;id=0', f'cmd=12;ok=1;id={first};id=0',
                 f'cmd=12;ok=1;id={first + 1}', f'cmd=12;ok=0;id={first + 1}'):
        node.ack_callback(Message(data=data))
        node.tick()
        assert node.awaiting == 12 and node.state == 'SENDING'
        assert published(node) == [(12, 1500.)]
    ack(node, 12)
    node.tick()
    ack(node, 12, request_id=first)
    assert node.awaiting == 14 and node.state == 'SENDING'


def test_previous_completion_cannot_close_active_odometry_or_release_motion(runtime):
    node = runtime
    dispatch(node)
    first = node.command_pub.messages[0].request_id
    node.complete_callback(Message(data='longitudinal'))
    complete(node, request_id=first)
    assert not node.motion_complete and node.axis_odom.end_stamp is None
    ack(node, 10)
    complete(node, 'horizontal', request_id=first)
    assert node.state == 'MOVING' and node.axis_odom.end_stamp is None
    complete(node)
    assert node.state == 'SETTLING' and node.axis_odom.end_stamp is not None


def test_ack_received_after_deadline_before_timer_fails_closed(runtime):
    start(runtime)
    runtime.tick()
    runtime.tick()
    refresh(runtime, advance=runtime.cfg['ack_timeout_s'] + .1)
    ack(runtime, 12)
    runtime.tick()
    assert runtime.state == 'ERROR'
    assert published(runtime) == [(12, 1500.)]


def test_late_completion_before_timer_cannot_advance(runtime):
    dispatch(runtime)
    ack(runtime, 10)
    runtime.test_clock.now = runtime.deadline + .1
    complete(runtime)
    assert runtime.state == 'ERROR'
    assert runtime.controller.position == (0., 0.)


def test_zero_lateral_offset_disallows_detour(runtime):
    node = runtime
    assert node.cfg['max_lateral_offset_m'] == 0.
    raycast_scene(node, (0., 0.), (-0.10, 0.10, 0.75, 0.95))
    start(node)
    for _ in range(4):
        node.tick()
    assert node.state == 'BLOCKED'
    assert published(node) == []


def test_positive_limit_allows_calibrated_x_command(runtime):
    node = runtime
    node.cfg['max_lateral_offset_m'] = .6
    raycast_scene(node, (0., 0.), (-0.10, 0.10, 0.75, 0.95))
    start(node)
    node.tick()
    assert node.segment.direction == '+X'
    for command in (13, 15, 9):
        node.tick()
        assert node.awaiting == command
        ack(node, command)
    assert node.state == 'MOVING'
