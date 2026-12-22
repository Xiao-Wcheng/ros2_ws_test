"""Run the existing chassis commands as scan-checked, non-interruptible segments.

PLC completion is authoritative. Odometry checks the result; it never invents
a PLC completion. Pause/cancel prevent the NEXT segment and cannot brake.
"""

import math
import re
import secrets
import time
from copy import deepcopy
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from robot_interfaces.msg import ChassisCommand
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from rebar_coverage.path_generator import generate_serpentine_path
from rebar_coverage.path_executor import motion_step_to_commands
from robot_navigation.geometry import FootprintBounds, swept_bounds
from robot_navigation.scan_geometry import finite_hit_points_base, swept_frontier_block_reason, conservative_single_zero_ranges
from robot_executor.stepped_motion import SteppedMotionController


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) / 1e9


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class AxisOdometry:
    """Measured travel on the commanded rail axis; never a target-distance model.

    Stationary samples refresh the raw baseline without moving the chassis. A PLC
    trigger opens one axis until a post-completion sample closes it. Errors and
    pause requests do not close an axis: the PLC can still be moving.
    """
    def __init__(self, footprint):
        x0, x1, y0, y1 = footprint
        self.radius = math.hypot(max(abs(x0), abs(x1)), max(abs(y0), abs(y1)))
        self.latest_stamp = self.stamp = None
        self.raw = None
        self.raw_speed = None
        self.position = (0., 0.)
        self.active = None
        self.end_stamp = None

    def begin(self, direction):
        if self.raw is None or self.active is not None:
            raise ValueError('Axis odometry not ready for a new PLC segment')
        self.active = (direction, self.raw, self.position)
        self.end_stamp = None

    def complete(self, axis, stamp):
        if self.active is None or self.end_stamp is not None:
            return
        expected = 'horizontal' if self.active[0].endswith('X') else 'longitudinal'
        if axis == expected:
            self.end_stamp = stamp

    def update(self, msg):
        stamp = stamp_seconds(msg.header.stamp)
        # Invalid data still supersedes older packets, but cannot move the
        # position or the timing baseline used to integrate the next sample.
        if self.latest_stamp is not None and stamp <= self.latest_stamp:
            return None
        self.latest_stamp = stamp
        if msg.header.frame_id != 'odom_lidar' or msg.child_frame_id != 'base_footprint':
            raise ValueError('Expected /odom_lidar in odom_lidar / base_footprint frames')
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        twist = msg.twist.twist
        # Bound the speed anywhere on the configured planar footprint, even
        # for pure rotation about a stationary base_footprint origin.
        speed = math.hypot(twist.linear.x, twist.linear.y) + self.radius * abs(twist.angular.z)
        if not all(math.isfinite(v) for v in (stamp, p.x, p.y, q.x, q.y, q.z, q.w,
                                               speed, twist.angular.z)):
            raise ValueError('Non-finite lidar odometry')
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not math.isfinite(norm) or norm < 1e-6:
            raise ValueError('Invalid lidar odometry quaternion')
        x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
        raw = (p.x, p.y, math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))
        old = self.position
        if self.active is not None:
            direction, (rx, ry, heading), (ox, oy) = self.active
            c, s = math.cos(heading), math.sin(heading)
            dx, dy = p.x-rx, p.y-ry
            # Retain signed measured travel, including reverse/short/overshoot.
            # No speed integration, target snapping, or per-sample deadband.
            self.position = ((ox+c*dx+s*dy, oy) if direction.endswith('X')
                             else (ox, oy-s*dx+c*dy))
            if self.end_stamp is not None and stamp > self.end_stamp:
                self.active = None
                self.end_stamp = None
        out = deepcopy(msg)
        out.header.frame_id = 'odom'
        out.pose.pose.position.x, out.pose.pose.position.y = self.position
        out.pose.pose.position.z = 0.
        out.pose.pose.orientation.x = out.pose.pose.orientation.y = out.pose.pose.orientation.z = 0.
        out.pose.pose.orientation.w = 1.
        dt = stamp-self.stamp if self.stamp is not None else 0.
        v, a = out.twist.twist.linear, out.twist.twist.angular
        v.x, v.y = ((self.position[0]-old[0])/dt, (self.position[1]-old[1])/dt) if dt > 0 else (0., 0.)
        v.z = a.x = a.y = a.z = 0.
        # Preserve raw uncertainty; the geometric constraint is not new sensor
        # evidence that would justify zero covariance.
        self.raw, self.raw_speed, self.stamp = raw, speed, stamp
        return out


class RealExecutor(Node):
    def __init__(self):
        super().__init__('real_executor')
        defaults = dict(
            width_m=0.15, length_m=1.5, rebar_pitch_m=0.15,
            lateral_step_rebars=3, start_longitudinal_direction='+Y',
            longitudinal_speed_m_s=0.05,
            lateral_speed_m_s=0.025, clearance_m=0.10,
            hidden_extent_m=0.30, max_lateral_offset_m=0.0,
            footprint=[-0.3379, 0.7447, -0.3325, 0.3325],
            laser_x_m=-0.14, laser_y_m=0.0, laser_yaw_rad=math.pi,
            sensor_timeout_s=1.0, ack_timeout_s=3.0,
            motion_timeout_s=30.0, settle_timeout_s=8.0,
            stationary_speed_m_s=0.02, settle_time_s=0.4,
            pose_tolerance_m=0.08, yaw_tolerance_rad=0.10,
            positive_x_command=9, negative_x_command=8,
            min_scan_hits=20, min_direction_hits=3,
            require_full_scan_visibility=True,
            pause_before_detour=False, bypass_direction='',
            stationary_scan_mode=False,
            allow_detour_past_endpoint=False,
        )
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.cfg = {key: self.get_parameter(key).value for key in defaults}
        self.validate_config()
        self.body = FootprintBounds(*self.cfg['footprint'])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.command_pub = self.create_publisher(ChassisCommand, '/plc/chassis_command', 10)
        # Only one command may be outstanding. The trigger remains the last
        # command until its matching completion, even if its ACK arrives late.
        self.request_id = secrets.randbits(32) << 32
        self.status_pub = self.create_publisher(String, '/coverage_state', latched)
        self.path_pub = self.create_publisher(Path, '/coverage_active_segment', latched)
        self.route_pub = self.create_publisher(Path, '/coverage_original_segment', latched)
        self.detour_pub = self.create_publisher(Path, '/coverage_detour_path', latched)
        self.body_pub = self.create_publisher(PolygonStamped, '/robot_navigation/footprint', latched)
        self.body_outline_pub = self.create_publisher(PolygonStamped, '/robot_navigation/body_footprint', latched)
        self.axis_odom = AxisOdometry(self.cfg['footprint'])
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.odom_tf = TransformBroadcaster(self)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_lidar', self.lidar_odom_callback, qos_profile_sensor_data)
        self.create_subscription(String, '/chassis_command_ack', self.ack_callback, 10)
        self.create_subscription(String, '/plc_motion_complete', self.complete_callback, 10)
        self.create_subscription(String, '/plc_motion_fault', self.fault_callback, 10)
        self.ready_client = self.create_client(Trigger, '/chassis_ready')
        self.create_service(Trigger, '/coverage_start', self.start_callback)
        self.create_service(Trigger, '/coverage_pause', self.pause_callback)
        self.create_service(Trigger, '/coverage_resume', self.resume_callback)
        self.create_service(Trigger, '/coverage_stop', self.stop_callback)
        self.state, self.reason = 'IDLE', 'Call /coverage_start when the chassis is ready.'
        self.scan = self.odom = self.controller = self.anchor = None
        self.lidar_anchor_yaw = None
        self.scan_received = self.odom_received = 0.0
        self.scan_sequence = 0
        self.last_scan_stamp = float('-inf')
        self.segment = self.awaiting = None
        self.commands = []
        self.motion_sent = self.motion_ack = self.motion_complete = False
        self.pause_requested = self.cancel_requested = False
        self.after_scan_stamp = float('-inf')
        self.after_scan_sequence = -1
        self.stationary_since = None
        self.deadline = 0.0
        self.last_status = None
        self.last_detour_points = None
        self.ready_future = None
        self.create_timer(0.05, self.tick)
        # The first polygon can precede the first odom TF. Re-publish even in
        # IDLE so RViz can recover after TF becomes available or is reopened.
        self.create_timer(0.5, self.publish_footprint)
        self.set_state('IDLE', self.reason)
        self.publish_footprint()
        self.get_logger().info('Static obstacle execution: planned Y legs and integer-rebar X batches; NO mid-segment stop.')

    def validate_config(self):
        c = self.cfg
        for key, value in c.items():
            if isinstance(value, str):
                continue
            values = value if isinstance(value, list) else [value]
            if not all(math.isfinite(float(item)) for item in values):
                raise ValueError(f'{key} must be finite')
        if c['start_longitudinal_direction'] not in ('+Y', '-Y'):
            raise ValueError('start_longitudinal_direction must be +Y or -Y')
        if {c['positive_x_command'], c['negative_x_command']} != {8, 9}:
            raise ValueError('X direction commands must be 8 and 9')
        if c['bypass_direction'] not in ('', '+X', '-X'):
            raise ValueError('bypass_direction must be empty, +X or -X')
        if c['max_lateral_offset_m'] < 0:
            raise ValueError('max_lateral_offset_m must be nonnegative; 0 forbids lateral detours')
        positive = ('width_m', 'length_m', 'rebar_pitch_m',
                    'lateral_step_rebars', 'longitudinal_speed_m_s', 'lateral_speed_m_s',
                    'sensor_timeout_s', 'ack_timeout_s', 'motion_timeout_s',
                    'settle_timeout_s', 'settle_time_s', 'pose_tolerance_m',
                    'yaw_tolerance_rad', 'stationary_speed_m_s', 'min_scan_hits',
                    'min_direction_hits')
        if any(c[name] <= 0 for name in positive):
            raise ValueError('Dimensions, speeds, timeouts and tolerances must be positive')
        if (c['longitudinal_speed_m_s'] > 0.05
                or c['lateral_speed_m_s'] > 0.040 or abs(c['rebar_pitch_m'] - 0.15) > 1e-9):
            raise ValueError('First real test: Y speed <=50 mm/s, X speed <=40 mm/s, pitch=150 mm')
        if c['clearance_m'] < 0.10 or c['hidden_extent_m'] < 0:
            raise ValueError('Keep at least 100 mm body clearance and nonnegative hidden extent')

    def set_state(self, state, reason):
        self.state, self.reason = state, reason
        if state in ('IDLE', 'ERROR', 'CANCELLED', 'COMPLETED'):
            self.publish_detour(clear=True)
        text = f'{state}: {reason}'
        if text != self.last_status:
            self.last_status = text
            self.status_pub.publish(String(data=text))
            self.get_logger().info(text)

    def fail(self, reason):
        self.commands.clear()
        self.awaiting = None
        self.pause_requested = True
        motion = ('An issued PLC segment may still be moving.' if self.motion_sent
                  else 'This segment motion trigger was not sent.')
        self.set_state('ERROR', reason + '; no further commands. ' + motion)

    def clock_outlier(self, stamp):
        # Do not let a corrupt future timestamp suppress all later samples.
        return not math.isfinite(stamp) or stamp > self.get_clock().now().nanoseconds / 1e9 + 0.2

    def scan_callback(self, msg):
        stamp = stamp_seconds(msg.header.stamp)
        if self.clock_outlier(stamp):
            self.scan = self.stationary_since = None
            return
        if stamp <= self.last_scan_stamp:
            return
        self.last_scan_stamp = stamp
        checked_scan = deepcopy(msg)
        if self.cfg['require_full_scan_visibility']:
            checked_scan.ranges = conservative_single_zero_ranges(
                msg.ranges, msg.angle_increment, msg.range_min, msg.range_max)
        self.scan, self.scan_received = checked_scan, time.monotonic()
        self.scan_sequence += 1

    def update_stationary_window(self, msg):
        stamp, now = stamp_seconds(msg.header.stamp), time.monotonic()
        timeout = self.cfg['sensor_timeout_s']
        if (self.odom is None or now - self.odom_received > timeout
                or stamp - stamp_seconds(self.odom.header.stamp) > timeout):
            self.stationary_since = None
        self.odom, self.odom_received = msg, now
        v = msg.twist.twist.linear
        speed = max(math.hypot(v.x, v.y), self.axis_odom.raw_speed)
        drift = (angle_difference(self.axis_odom.raw[2], self.lidar_anchor_yaw)
                 if self.lidar_anchor_yaw is not None else 0.)
        if (not math.isfinite(speed) or speed > self.cfg['stationary_speed_m_s']
                or abs(drift) > self.cfg['yaw_tolerance_rad']
                or stamp <= self.after_scan_stamp
                or (self.motion_sent and self.state != 'SETTLING')):
            self.stationary_since = None
        elif self.stationary_since is None:
            self.stationary_since = (now, stamp)

    def lidar_odom_callback(self, msg):
        try:
            if self.clock_outlier(stamp_seconds(msg.header.stamp)):
                raise ValueError('Invalid lidar odometry timestamp')
            constrained = self.axis_odom.update(msg)
        except ValueError as error:
            # A bad new sample invalidates the last stop check. Preserve the
            # integration baseline and the outstanding PLC segment.
            self.odom = self.stationary_since = None
            self.get_logger().warning(str(error))
            return  # Do not make stale/invalid sensor data appear fresh.
        if constrained is None:
            return
        self.update_stationary_window(constrained)
        self.odom_pub.publish(constrained)
        transform = TransformStamped()
        transform.header = constrained.header
        transform.child_frame_id = 'base_footprint'
        transform.transform.translation.x = constrained.pose.pose.position.x
        transform.transform.translation.y = constrained.pose.pose.position.y
        transform.transform.rotation = constrained.pose.pose.orientation
        self.odom_tf.sendTransform(transform)

    def pose(self):
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        values = (p.x, p.y, q.x, q.y, q.z, q.w,
                  self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y)
        if not all(math.isfinite(v) for v in values):
            raise ValueError('Odometry contains non-finite values')
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if norm < 1e-6:
            raise ValueError('Odometry has an invalid quaternion')
        x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
        return p.x, p.y, math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))

    def sensors_ready(self):
        now, ros_now = time.monotonic(), self.get_clock().now().nanoseconds / 1e9
        for name, msg, received in (('scan', self.scan, self.scan_received), ('odom', self.odom, self.odom_received)):
            if msg is None or now - received > self.cfg['sensor_timeout_s']:
                raise ValueError(f'Waiting for fresh /{name}')
            age = ros_now - stamp_seconds(msg.header.stamp)
            if age < -0.2 or age > self.cfg['sensor_timeout_s']:
                raise ValueError(f'/{name} timestamp is stale or ahead of ROS clock')
        if self.scan.header.frame_id != 'laser_link' or self.odom.header.frame_id != 'odom':
            raise ValueError('Expected laser_link scan and odom-frame odometry')
        self.pose()
        if not (math.isfinite(self.scan.angle_increment) and self.scan.angle_increment > 0
                and math.isfinite(self.scan.angle_min) and self.scan.range_max > self.scan.range_min >= 0):
            raise ValueError('Invalid scan geometry')
        return True

    def scan_points(self):
        scan, c = self.scan, self.cfg
        points = finite_hit_points_base(
            ranges=scan.ranges, angle_min=scan.angle_min, angle_increment=scan.angle_increment,
            range_min=scan.range_min, range_max=scan.range_max,
            laser_x_m=c['laser_x_m'], laser_y_m=c['laser_y_m'], laser_yaw_rad=c['laser_yaw_rad'])
        if len(points) < c['min_scan_hits']:
            raise ValueError('Too few valid lidar returns; no step can be checked')
        return points

    def blocked_directions(self, points):
        # A missing/masked sector is not a clear corridor. In particular, the
        # previous full-distance +X mask must not silently authorize +X motion.
        angles = [math.atan2(y-self.cfg['laser_y_m'], x-self.cfg['laser_x_m']) for x, y in points]
        blocked = []
        for direction, angle in (('+X', 0), ('-X', math.pi), ('+Y', math.pi/2), ('-Y', -math.pi/2)):
            # Full candidate distances are checked by motion_check, not by a
            # fixed short probe which could authorize only part of a long leg.
            if sum(abs(angle_difference(a, angle)) <= math.radians(20) for a in angles) < self.cfg['min_direction_hits']:
                blocked.append(direction)
        return tuple(blocked)

    def motion_check(self, direction, distance):
        if not self.frontier_observed(direction, distance):
            return False
        if direction.endswith('X'):
            target_x = self.controller.position[0] + (distance if direction == '+X' else -distance)
            original_x = self.controller.steps[self.controller.step_index].target_x_m
            if abs(target_x-original_x) > self.cfg['max_lateral_offset_m'] + 1e-6:
                return False
        return True

    def frontier_observed(self, direction, distance):
        return self.frontier_block_reason(direction, distance) is None

    def frontier_block_reason(self, direction, distance):
        # Missing rays represent neither obstacles nor free space.
        # Static hit mode uses measured hits for the complete body sweep;
        # sensor freshness, directional hit counts and PLC checks still apply.
        if not self.cfg['require_full_scan_visibility']:
            return None
        scan, c = self.scan, self.cfg
        return swept_frontier_block_reason(
            ranges=scan.ranges, angle_min=scan.angle_min, angle_increment=scan.angle_increment,
            range_min=scan.range_min, range_max=scan.range_max,
            laser_x_m=c['laser_x_m'], laser_y_m=c['laser_y_m'], laser_yaw_rad=c['laser_yaw_rad'],
            direction=direction, distance_m=distance,
            footprint=self.body.expanded(c['clearance_m']))

    def local_pose(self):
        x, y, yaw = self.pose()
        ax, ay, heading = self.anchor
        c, s = math.cos(heading), math.sin(heading)
        return c*(x-ax)+s*(y-ay), -s*(x-ax)+c*(y-ay), angle_difference(yaw, heading)

    def verify_pose(self, target):
        x, y, yaw = self.local_pose()
        if math.hypot(x-target[0], y-target[1]) > self.cfg['pose_tolerance_m']:
            raise ValueError(f'PLC completed but odometry differs from target: measured=({x:.3f},{y:.3f}), target={target}')
        if self.axis_odom.raw is None or self.lidar_anchor_yaw is None:
            raise ValueError('Missing lidar heading reference')
        drift = angle_difference(self.axis_odom.raw[2], self.lidar_anchor_yaw)
        if max(abs(yaw), abs(drift)) > self.cfg['yaw_tolerance_rad']:
            raise ValueError('Chassis heading drift exceeds the configured tolerance')

    def start_callback(self, _request, response):
        if self.state != 'IDLE':
            response.success, response.message = False, 'Already started; use resume, or restart after a completed/cancelled test.'
            return response
        try:
            self.sensors_ready()
            self.scan_points()
            if not self.stationary():
                raise ValueError('Wait for the chassis to stand still')
            if not self.ready_client.service_is_ready():
                raise ValueError('/chassis_ready is unavailable; check the S7 bridge')
        except ValueError as error:
            response.success, response.message = False, str(error)
            return response
        self.set_state('CHECKING', 'Checking PLC connection and previous motion completion')
        self.pause_requested = self.cancel_requested = False
        self.deadline = time.monotonic() + self.cfg['ack_timeout_s']
        future = self.ready_client.call_async(Trigger.Request())
        self.ready_future = future
        future.add_done_callback(self.ready_callback)
        response.success, response.message = True, 'Start requested; /coverage_state reports PLC check and execution.'
        return response

    def ready_callback(self, future):
        if self.state != 'CHECKING' or future is not self.ready_future:
            return
        self.ready_future = None
        if time.monotonic() > self.deadline:
            self.set_state('IDLE', 'PLC ready check timed out; no command sent')
            return
        try:
            result = future.result()
            if not result.success:
                raise ValueError(result.message)
            self.sensors_ready()
            if not self.stationary():
                raise ValueError('Chassis moved during startup')
            c = self.cfg
            self.anchor = self.pose()
            if not c['stationary_scan_mode']:
                # The route remains in locked /odom; only the drift check uses
                # the independent heading in /odom_lidar at task acceptance.
                self.lidar_anchor_yaw = self.axis_odom.raw[2]
            steps = generate_serpentine_path(c['width_m'], c['length_m'], c['rebar_pitch_m'],
                                            c['lateral_step_rebars'], c['longitudinal_speed_m_s'],
                                            c['lateral_speed_m_s'], c['start_longitudinal_direction'])
            if c['start_longitudinal_direction'] == '-Y':
                for step in steps:
                    step.target_y_m -= c['length_m']
            self.controller = SteppedMotionController(steps, self.body,
                rebar_pitch_m=c['rebar_pitch_m'],
                clearance_m=c['clearance_m'], hidden_extent_m=c['hidden_extent_m'],
                lateral_speed_m_s=c['lateral_speed_m_s'],
                pause_before_detour=c['pause_before_detour'],
                bypass_direction=c['bypass_direction'],
                allow_detour_past_endpoint=c['allow_detour_past_endpoint'])
            self.route_pub.publish(self.make_path([(0., 0.)] + [(s.target_x_m, s.target_y_m) for s in steps]))
            self.set_state('READY', 'PLC ready; checking the full planned segment')
        except Exception as error:
            self.set_state('IDLE', f'Start rejected: {error}')

    def pause_callback(self, _request, response):
        if self.state == 'IDLE':
            response.success, response.message = False, 'No task is running.'
            return response
        self.pause_requested = True
        response.success, response.message = True, 'Pause requested: current PLC segment must finish; no next segment will start.'
        return response

    def stop_callback(self, _request, response):
        if self.state == 'IDLE':
            response.success, response.message = False, 'No task is running.'
            return response
        self.pause_requested = self.cancel_requested = True
        response.success, response.message = True, 'Cancel requested: this is NOT a physical stop; current PLC segment must finish.'
        return response

    def resume_callback(self, _request, response):
        if self.state != 'PAUSED' or self.cancel_requested:
            response.success, response.message = False, 'Resume requires PAUSED (not cancelled/error).'
        else:
            self.pause_requested = False
            self.controller.resume()
            self.set_state('READY', 'Resumed; scan is checked before the next segment')
            response.success, response.message = True, 'Resumed'
        return response

    def fault_callback(self, msg):
        if self.state not in ('IDLE', 'COMPLETED', 'CANCELLED'):
            self.fail('PLC fault: ' + msg.data)

    def ack_callback(self, msg):
        if self.awaiting is None or self.state != 'SENDING':
            return
        ack = re.fullmatch(r'cmd=([0-9]{1,3});ok=([01]);id=([0-9]{1,20})', msg.data)
        if not ack or int(ack[3]) != self.request_id:
            return
        if time.monotonic() > self.deadline:
            self.fail('SENDING timeout; uncertain command is never automatically retried')
            return
        cmd, ok = int(ack[1]), ack[2] == '1'
        if cmd != self.awaiting:
            self.fail('Unexpected command ACK; run only one command publisher')
            return
        self.awaiting = None
        if not ok:
            self.fail(f'PLC rejected cmd={cmd}')
            return
        if cmd in (8, 9, 10, 11):
            self.motion_ack = True
            # Whole planned legs may take longer than the previous 30 s cap.
            # PLC speed registers contain integer mm/s, matching the bridge.
            speed_m_s = int(self.segment.speed_m_s * 1000.) / 1000.
            self.deadline = (time.monotonic() + self.segment.distance_m / speed_m_s
                             + self.cfg['motion_timeout_s'])
            self.set_state('MOVING', 'Waiting for PLC completion; this segment cannot be interrupted')
            if self.motion_complete:
                self.begin_settling()

    def complete_callback(self, msg):
        if not self.motion_sent or self.motion_complete:
            return
        event = re.fullmatch(r'([a-z]+);id=([0-9]{1,20})', msg.data)
        if not event or int(event[2]) != self.request_id:
            return
        axis = 'horizontal' if self.segment.direction.endswith('X') else 'longitudinal'
        if event[1] != axis:
            self.fail('PLC completion axis does not match the commanded segment')
            return
        # Keep tracking a non-interruptible leg even after an ACK timeout or
        # fault. Only matching PLC completion closes the odometry motion gate.
        if not self.cfg['stationary_scan_mode']:
            self.axis_odom.complete(axis, self.get_clock().now().nanoseconds / 1e9)
        if self.state not in ('SENDING', 'MOVING'):
            return
        if time.monotonic() > self.deadline:
            self.fail(f'{self.state} timeout; uncertain command is never automatically retried')
            return
        self.motion_complete = True
        self.after_scan_stamp = self.get_clock().now().nanoseconds / 1e9
        self.after_scan_sequence = self.scan_sequence
        if self.motion_ack:
            self.begin_settling()

    def begin_settling(self):
        self.deadline = time.monotonic() + self.cfg['settle_timeout_s']
        self.stationary_since = None
        self.set_state('SETTLING', 'PLC completed; waiting for a new scan and stationary odometry')

    def stationary(self):
        # A single quiet sample followed by timer ticks is insufficient.
        if self.odom is None or self.stationary_since is None:
            return False
        first_received, first_stamp = self.stationary_since
        return min(self.odom_received - first_received,
                   stamp_seconds(self.odom.header.stamp) - first_stamp) >= self.cfg['settle_time_s']

    def segment_block_reason(self, points):
        return self.motion_block_reason(points, self.segment.direction, self.segment.distance_m)

    def motion_block_reason(self, points, direction, distance):
        bounds = swept_bounds(0., 0., direction, distance, self.body.expanded(self.cfg['clearance_m']))
        for x, y in points:
            if bounds.x_min <= x <= bounds.x_max and bounds.y_min <= y <= bounds.y_max:
                return (f'{direction} {distance*1000:.0f} mm: obstacle hit in swept body/clearance '
                        f'at base x={x:.3f} m, y={y:.3f} m')
        if direction in self.blocked_directions(points):
            return f'{direction}: too few valid lidar hits in the direction sector'
        reason = self.frontier_block_reason(direction, distance)
        if reason:
            return f'{direction} {distance*1000:.0f} mm: {reason}'
        if direction.endswith('X'):
            original_x = self.controller.steps[self.controller.step_index].target_x_m
            target_x = self.controller.position[0] + (distance if direction == '+X' else -distance)
            if abs(target_x-original_x) > self.cfg['max_lateral_offset_m']+1e-6:
                return 'Detour exceeds max_lateral_offset_m'
        return None

    def tick(self):
        try:
            self.tick_checked()
        except ValueError as error:
            if self.motion_sent or self.awaiting is not None:
                self.fail(str(error))
            elif self.controller is not None and self.state not in ('ERROR', 'CANCELLED', 'COMPLETED'):
                self.set_state('BLOCKED', str(error))

    def tick_checked(self):
        now = time.monotonic()
        if self.state in ('IDLE', 'ERROR', 'CANCELLED', 'COMPLETED', 'PAUSED'):
            return
        if self.state == 'CHECKING':
            if now > self.deadline:
                self.ready_future = None
                self.set_state('IDLE', 'PLC ready check timed out; no command sent')
            return
        if self.state in ('MOVING', 'SETTLING') or (self.state == 'SENDING' and self.awaiting is not None):
            if now > self.deadline:
                self.fail(f'{self.state} timeout; uncertain command is never automatically retried')
                return
        # An issued segment cannot be interrupted.
        # Preserve its ACK/completion handshake through temporary sensor gaps;
        # deadlines still apply, and no next command can use stale data.
        if self.state == 'MOVING' or (self.state == 'SENDING' and self.motion_sent):
            return
        if self.state == 'SETTLING':
            try:
                self.sensors_ready()
                self.scan_points()
            except ValueError as error:
                self.stationary_since = None
                self.set_state('SETTLING', 'PLC completed; waiting for sensor recovery: ' + str(error))
                return
        else:
            self.sensors_ready()
        if self.state == 'SETTLING':
            if (self.scan_sequence <= self.after_scan_sequence
                    or stamp_seconds(self.scan.header.stamp) <= self.after_scan_stamp
                    or stamp_seconds(self.odom.header.stamp) <= self.after_scan_stamp):
                return
            if not self.stationary():
                return
            self.verify_pose((self.segment.target_x_m, self.segment.target_y_m))
            self.controller.complete_segment()
            self.publish_detour()
            self.segment = None
            self.motion_sent = self.motion_ack = self.motion_complete = False
            self.set_state('READY', 'Segment complete; checking next segment')
        if self.state == 'SENDING' or (self.state == 'BLOCKED' and self.commands):
            if self.awaiting is not None:
                return
            if self.pause_requested and not self.motion_sent:
                # Registers may have been written, but the trigger was not.
                # Retaining the prepared segment allows a fresh scan on resume.
                self.commands.clear()
                self.controller.pause()
                self.set_state('CANCELLED' if self.cancel_requested else 'PAUSED', 'No motion trigger sent; next segment withheld')
                return
            if not self.cfg['stationary_scan_mode']:
                # Feedback can change while waiting for register ACKs.
                self.verify_pose(self.controller.position)
                if not self.stationary():
                    self.set_state('BLOCKED', 'Waiting for stationary odometry before sending commands')
                    return
            points = self.scan_points()
            reason = self.segment_block_reason(points)
            if reason:
                self.set_state('BLOCKED', reason + '; motion trigger not sent; waiting for a clear scan')
                return
            self.set_state('SENDING', f'{self.segment.direction}: scan clear; continuing unsent commands')
            if self.request_id & 0xffffffff == 0xffffffff:
                self.fail('PLC request ID sequence exhausted; restart the executor')
                return
            cmd, value = self.commands.pop(0)
            self.awaiting = cmd
            self.request_id += 1
            if cmd in (8, 9, 10, 11):
                if not self.cfg['stationary_scan_mode']:
                    self.axis_odom.begin(self.segment.direction)
                self.motion_sent = True
            self.deadline = now + self.cfg['ack_timeout_s']
            self.command_pub.publish(ChassisCommand(
                cmd=int(cmd), value=float(value), request_id=self.request_id))
            return
        if self.pause_requested:
            self.controller.pause()
            self.set_state('CANCELLED' if self.cancel_requested else 'PAUSED', 'At segment boundary; no next command')
            return
        if self.controller.completed:
            self.set_state('COMPLETED', 'Coverage route completed from PLC feedback and odometry checks')
            return
        self.verify_pose(self.controller.position)
        if not self.stationary():
            self.set_state('BLOCKED', 'Waiting for stationary odometry before a new segment')
            return
        points = self.scan_points()
        if self.segment is None:
            self.segment = self.controller.next_segment(
                points, blocked_directions=self.blocked_directions(points), motion_check=self.motion_check)
        self.publish_detour()
        if self.segment is None:
            if self.controller.awaiting_detour_resume:
                self.set_state('PAUSED', self.controller.message)
                return
            reason = self.controller.message
            if not self.controller.completed and self.controller.phase == 'COVERAGE':
                step = self.controller.steps[self.controller.step_index]
                distance = (abs(step.target_x_m-self.controller.position[0]) if step.direction.endswith('X')
                            else abs(step.target_y_m-self.controller.position[1]))
                detail = self.motion_block_reason(points, step.direction, distance)
                if detail:
                    reason += '; original route: ' + detail
            self.set_state('COMPLETED' if self.controller.completed else 'BLOCKED', reason)
            return
        original_x = self.controller.steps[self.controller.step_index].target_x_m
        if abs(self.segment.target_x_m-original_x) > self.cfg['max_lateral_offset_m']+1e-6:
            self.fail('Detour exceeds max_lateral_offset_m; check available rebar support')
            return
        reason = self.segment_block_reason(points)
        if reason:
            self.set_state('BLOCKED', reason + '; motion trigger not sent')
            return
        self.commands = motion_step_to_commands(self.segment)
        self.commands = [(self.cfg['positive_x_command'] if cmd == 8 else self.cfg['negative_x_command'] if cmd == 9 else cmd, value)
                         for cmd, value in self.commands]
        self.path_pub.publish(self.make_path([self.controller.position, (self.segment.target_x_m, self.segment.target_y_m)]))
        self.publish_footprint()
        self.deadline = now + self.cfg['ack_timeout_s']
        self.set_state('SENDING', f'{self.segment.direction} {self.segment.distance_m*1000:.0f} mm; phase={self.controller.phase}')

    def publish_detour(self, clear=False):
        # Future legs are a preview. Execution still checks each complete leg
        # against a new scan after the preceding PLC motion has finished.
        points = () if clear or self.controller is None else self.controller.detour_waypoints()
        if points != self.last_detour_points:
            self.detour_pub.publish(self.make_path(points))
            self.last_detour_points = points

    def make_path(self, points):
        msg = Path()
        msg.header.frame_id, msg.header.stamp = 'odom', self.get_clock().now().to_msg()
        if not points:
            return msg
        ax, ay, yaw = self.anchor
        c, s = math.cos(yaw), math.sin(yaw)
        heading = yaw
        for index, (x, y) in enumerate(points):
            if index + 1 < len(points):
                nx, ny = points[index + 1]
                heading = yaw + math.atan2(ny-y, nx-x)
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = ax+c*x-s*y, ay+s*x+c*y
            pose.pose.orientation.z = math.sin(heading / 2.)
            pose.pose.orientation.w = math.cos(heading / 2.)
            msg.poses.append(pose)
        return msg

    def publish_footprint(self):
        stamp = self.odom.header.stamp if self.odom is not None else self.get_clock().now().to_msg()
        for publisher, b, height in (
                (self.body_outline_pub, self.body, 0.025),
                (self.body_pub, self.body.expanded(self.cfg['clearance_m']), 0.03)):
            msg = PolygonStamped()
            msg.header.frame_id, msg.header.stamp = 'base_footprint', stamp
            msg.polygon.points = [Point32(x=float(x), y=float(y), z=height) for x, y in
                                  ((b.x_min, b.y_min), (b.x_max, b.y_min),
                                   (b.x_max, b.y_max), (b.x_min, b.y_max))]
            publisher.publish(msg)


class StationaryScanExecutor(RealExecutor):
    """Optional PLC-completion bookkeeping with obstacle checks in body frame.

    No laser odometry is used in this mode. /odom and paths are NOMINAL,
    advanced only after a matching acknowledged PLC segment and settled scans;
    they are not measured travel. /scan_stationary is display/mapping only.
    Actual obstacle decisions always use original timestamped /scan messages.
    """
    def __init__(self):
        self.nominal_xy = (0., 0.)
        self.quiet_scans = deque(maxlen=3)
        self.quiet_since = None
        self.display_sequence = -1
        super().__init__()
        self.stationary_scan_pub = self.create_publisher(LaserScan, '/scan_stationary', 10)
        if self.cfg['stationary_scan_mode']:
            self.get_logger().warning(
                'stationary_scan_mode: PLC completion + settled body-frame scans; '
                '/odom/TF/path are nominal command bookkeeping, NOT measured position.')

    def set_state(self, state, reason):
        if self.cfg['stationary_scan_mode']:
            if state == 'COMPLETED':
                reason = 'Nominal route completed from PLC segment feedback and stationary obstacle checks; not measured localization'
            elif reason == 'Waiting for stationary odometry before a new segment':
                reason = 'Waiting for consistent stationary scans before a new segment'
        super().set_state(state, reason)

    def scan_callback(self, msg):
        before = self.scan_sequence
        super().scan_callback(msg)
        if not self.cfg['stationary_scan_mode']:
            return
        if self.scan is None:
            self.quiet_scans.clear()
            self.quiet_since = None
            return
        if self.scan_sequence == before:
            return
        # No in-motion scan enters the stationary evidence window.
        if (self.motion_sent and self.state != 'SETTLING') or (
                self.state == 'SETTLING' and stamp_seconds(msg.header.stamp) <= self.after_scan_stamp):
            self.quiet_scans.clear()
            self.quiet_since = None
            return
        scan = self.scan
        valid = lambda r: math.isfinite(r) and scan.range_min <= r <= scan.range_max
        consistent = sum(valid(r) for r in scan.ranges) >= self.cfg['min_scan_hits']
        if self.quiet_scans:
            previous = self.quiet_scans[-1]
            same_geometry = (len(previous.ranges) == len(scan.ranges)
                and previous.header.frame_id == scan.header.frame_id
                and abs(previous.angle_min-scan.angle_min) < 1e-6
                and abs(previous.angle_increment-scan.angle_increment) < 1e-6
                and 0 < stamp_seconds(scan.header.stamp)-stamp_seconds(previous.header.stamp)
                    <= self.cfg['sensor_timeout_s'])
            deltas = sorted(abs(a-b) for a, b in zip(previous.ranges, scan.ranges)
                            if valid(a) and valid(b)) if same_geometry else []
            # A scan-consistency check, NOT an independent proof of zero motion.
            consistent = consistent and len(deltas) >= self.cfg['min_scan_hits'] and (
                deltas[int(.8*(len(deltas)-1))] <= .03)
        if not consistent:
            self.quiet_scans.clear()
            self.quiet_since = None
        if self.quiet_since is None:
            self.quiet_since = time.monotonic()
        self.quiet_scans.append(scan)

    def lidar_odom_callback(self, msg):
        if not self.cfg['stationary_scan_mode']:
            super().lidar_odom_callback(msg)

    def pose(self):
        return (*self.nominal_xy, 0.) if self.cfg['stationary_scan_mode'] else super().pose()

    def sensors_ready(self):
        if not self.cfg['stationary_scan_mode']:
            return super().sensors_ready()
        scan = self.scan
        now = self.get_clock().now().nanoseconds / 1e9
        if scan is None or time.monotonic()-self.scan_received > self.cfg['sensor_timeout_s']:
            raise ValueError('Waiting for fresh /scan')
        if not -.2 <= now-stamp_seconds(scan.header.stamp) <= self.cfg['sensor_timeout_s']:
            raise ValueError('/scan timestamp is stale or ahead of ROS clock')
        if scan.header.frame_id != 'laser_link':
            raise ValueError('Expected laser_link scan')
        if not (math.isfinite(scan.angle_increment) and scan.angle_increment > 0
                and math.isfinite(scan.angle_min) and scan.range_max > scan.range_min >= 0):
            raise ValueError('Invalid scan geometry')
        return True

    def stationary(self):
        if not self.cfg['stationary_scan_mode']:
            return super().stationary()
        return (len(self.quiet_scans) == 3 and self.quiet_since is not None
                and time.monotonic()-self.quiet_since >= self.cfg['settle_time_s'])

    def scan_points(self):
        if not self.cfg['stationary_scan_mode']:
            return super().scan_points()
        if not self.stationary():
            raise ValueError('Waiting for three consistent post-motion scans')
        # Union retains an obstacle seen in any of the three recent scans;
        # averaging ranges could erase a narrow obstacle or move its boundary.
        points, c = [], self.cfg
        for scan in self.quiet_scans:
            hit = finite_hit_points_base(ranges=scan.ranges, angle_min=scan.angle_min,
                angle_increment=scan.angle_increment, range_min=scan.range_min,
                range_max=scan.range_max, laser_x_m=c['laser_x_m'],
                laser_y_m=c['laser_y_m'], laser_yaw_rad=c['laser_yaw_rad'])
            if len(hit) < c['min_scan_hits']:
                raise ValueError('Too few valid lidar returns in a stationary scan')
            points.extend(hit)
        return points

    def blocked_directions(self, points):
        if self.cfg['stationary_scan_mode']:
            # Repeated observations of one beam must not count as three beams.
            points = super().scan_points()
        return super().blocked_directions(points)

    def verify_pose(self, target):
        if not self.cfg['stationary_scan_mode']:
            super().verify_pose(target)

    def begin_settling(self):
        if not self.cfg['stationary_scan_mode']:
            return super().begin_settling()
        self.quiet_scans.clear()
        self.quiet_since = None
        self.deadline = time.monotonic()+self.cfg['settle_timeout_s']
        self.set_state('SETTLING', 'PLC completed; waiting for three consistent new scans; lidar odometry is not used')

    def tick_checked(self):
        if self.cfg['stationary_scan_mode'] and self.state == 'SETTLING':
            if time.monotonic() > self.deadline:
                raise ValueError('SETTLING timeout; no consistent fresh scans after PLC completion')
            try:
                self.sensors_ready()
            except ValueError:
                self.quiet_scans.clear()
                self.quiet_since = None
                return
            if not self.stationary():
                return
            self.scan_points()
            if not (self.motion_ack and self.motion_complete and self.segment is not None):
                raise ValueError('Missing acknowledged PLC completion; no nominal progress allowed')
            segment = self.segment
            self.controller.complete_segment()
            self.nominal_xy = self.controller.position
            self.publish_detour()
            self.segment = None
            self.motion_sent = self.motion_ack = self.motion_complete = False
            self.set_state('READY', f'PLC {segment.direction} completed; nominal position={self.nominal_xy}; '
                           'checking obstacle clearance from stationary scans')
        super().tick_checked()

    def tick(self):
        super().tick()
        if not self.cfg['stationary_scan_mode']:
            return
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.frame_id, odom.header.stamp = 'odom', stamp
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.nominal_xy
        odom.pose.pose.orientation.w = 1.
        # Explicitly uncertain nominal bookkeeping, not a sensor covariance.
        for i in (0, 7, 14, 21, 28, 35):
            odom.pose.covariance[i] = odom.twist.covariance[i] = 1e6
        self.odom, self.odom_received = odom, time.monotonic()
        self.odom_pub.publish(odom)
        tf = TransformStamped()
        tf.header, tf.child_frame_id = odom.header, 'base_footprint'
        tf.transform.translation.x, tf.transform.translation.y = self.nominal_xy
        tf.transform.rotation = odom.pose.pose.orientation
        self.odom_tf.sendTransform(tf)
        if (not self.motion_sent and self.state not in ('MOVING', 'SETTLING', 'ERROR')
                and self.stationary() and self.display_sequence != self.scan_sequence):
            try:
                self.sensors_ready()
            except ValueError:
                return
            display = deepcopy(self.scan)
            # Display-only re-stamp aligns the settled scan with the newly
            # committed nominal TF. /scan and control timestamps stay intact.
            display.header.stamp = stamp
            self.stationary_scan_pub.publish(display)
            self.display_sequence = self.scan_sequence

def main(args=None):
    rclpy.init(args=args)
    node = StationaryScanExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().warning('Executor exiting: an issued PLC segment can still finish; software cannot interrupt it.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
