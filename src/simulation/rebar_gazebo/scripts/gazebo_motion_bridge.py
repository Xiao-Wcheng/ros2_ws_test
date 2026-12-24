#!/usr/bin/env python3
import math
import time
import threading

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from robot_interfaces.msg import ChassisCommand
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from chassis_scan_guard import (
    cardinal_clearances_from_scan,
    safety_hazard_with_hysteresis,
    scan_is_usable,
)


# Default 6 mm grid and nominal BZ-00 wheel profile, in metres. The
# longitudinal bar centre is 34 mm above the plate. The V flanks rise 5/27.
SLOPE = 5 / 27
FLANK_NORMAL = math.hypot(1, SLOPE)
BAR_R = 0.003
RAIL_Z = 0.025 + 3 * BAR_R
ROLL_RADIUS = 0.025 + BAR_R * SLOPE**2 / FLANK_NORMAL
SEATED_Z = RAIL_Z + 0.2842 + 0.025 + BAR_R * FLANK_NORMAL
FOOT_GAP = SEATED_Z - 0.28095 - (RAIL_Z + BAR_R)
STROKE = FOOT_GAP + 0.024
RAIL_TOLERANCE = 1e-6  # metres, allow float32 rebar counts from the executor
CHASSIS_JOINTS = ['J-lun1', 'J-lun2', 'J-lun3', 'J-lun4', 'J-DG1', 'J-qigang']


def chassis_path(dx, dy, pitch, slide, extension, duration, transfer_held=False):
    """Yield start, end and frame count per phase (relative X, Y, slide, rod)."""
    origin, ticks = 0., 15
    if transfer_held:
        # Keep X + slide fixed on the planted feet until the wheels reach
        # the first rail in the commanded direction, even when reversing.
        end_slide = -math.copysign(pitch / 2, dx)
        origin = slide - end_slide
        ticks = max(1, round(duration * 30 * origin / dx / 4))
        yield (0., 0., slide, STROKE), (origin, 0., end_slide, STROKE), 2 * ticks
        slide = end_slide
    start = (origin, 0., 0., 0.)
    if extension:
        yield (origin, 0., slide, extension), (origin, 0., slide, 0.), ticks
    if slide:
        yield (origin, 0., slide, 0.), start, ticks
    if transfer_held and abs(dx - origin) <= RAIL_TOLERANCE:
        return
    if not dx:
        yield start, (0., dy, 0., 0.), max(1, round(duration * 30))
        return

    # With the standard pitch each bar has one cycle. A partial detour or
    # resumed command may cover less. Never exceed the URDF ±100 mm slide.
    stride = min(pitch, 0.2)
    cycles = max(1, math.ceil((abs(dx - origin) / stride) - 1e-6))
    for i in range(cycles):
        x = start[0]
        end_x = dx if i == cycles - 1 else origin + math.copysign((i + 1) * stride, dx)
        half = (end_x - x) / 2
        ticks = max(1, round(duration * 30 * (end_x - x) / dx / 6))
        for target, n in (
            ((x, 0., half, 0.), 1), ((x, 0., half, STROKE), 1),
            ((end_x, 0., -half, STROKE), 2),
            ((end_x, 0., -half, 0.), 1), ((end_x, 0., 0., 0.), 1),
        ):
            yield start, target, n * ticks
            start = target


class GazeboMotionBridge(Node):
    def __init__(self):
        super().__init__('gazebo_motion_bridge')

        self.model_name = 'binding_robot'

        # ROS 坐标系名称
        self.odom_frame = 'odom'
        self.base_frame = 'base_footprint'

        # 小车初始位姿，必须与 spawn_robot.launch.py 保持一致
        self.initial_x = 0.3785
        self.initial_y = 0.30
        self.initial_z = SEATED_Z
        self.initial_yaw = 0.0

        # 当前 Gazebo 中的小车位姿
        self.x = self.initial_x
        self.y = self.initial_y
        self.z = self.initial_z
        self.yaw = self.initial_yaw
        self.slide = self.extension = 0.0
        self.transfer_held = False

        # 默认纵移参数
        self.forward_distance_mm = 300.0
        self.forward_speed_mm_s = 100.0

        # 横移默认按 3 根钢筋，每根间距 150mm
        pitch = self.declare_parameter('rebar_pitch_m', 0.15).value
        if not math.isfinite(pitch) or pitch <= 0.0:
            raise ValueError('rebar_pitch_m must be finite and positive')
        self.rebar_pitch_mm = pitch * 1000.0
        self.horizontal_rebar_count = 3.0
        self.horizontal_speed_mm_s = 100.0

        # 运动状态
        self.is_moving = False
        self.active_direction = None

        # 最底层激光安全互锁。这个互锁直接位于 Gazebo 运动桥中，
        # 不依赖 SLAM、map、odom->laser TF 或绕障状态机。只要当前
        # 运动方向的实时 /scan 进入保护距离，运动线程立即停止。
        self.safety_stop_enabled = True
        self.safety_stop_distance_m = 0.10
        self.safety_release_distance_m = 0.20
        self.safety_lateral_margin_m = 0.00
        self.laser_x_m = -0.14
        self.laser_y_m = 0.0
        self.laser_yaw_rad = math.pi / 2.0
        self.footprint_x_min_m = -0.3379
        self.footprint_x_max_m = 0.7557
        self.footprint_y_min_m = -0.3325
        self.footprint_y_max_m = 0.3325
        self.safety_stop_latched = False
        self.blocked_direction = None
        self.safety_scan_timeout_s = 0.50
        self.scan_lock = threading.Lock()
        self.latest_scan_monotonic = None
        self.latest_clearances = {
            '+X': None, '-X': None, '+Y': None, '-Y': None,
        }
        self.last_safety_reason = 'clear'

        # 当前在 odom 坐标系中的线速度，单位 m/s
        self.current_vx = 0.0
        self.current_vy = 0.0

        # 保证运动线程和复位操作不会同时修改 Gazebo 位姿
        self.motion_lock = threading.Lock()
        self.motion_worker = None
        # 里程计只读取已确认的位姿和速度，不等待 Gazebo 服务调用。
        self.pose_lock = threading.Lock()

        # 停止事件：
        # 未设置时继续运动，设置后运动线程立即退出
        self.stop_event = threading.Event()

        # 复位服务在默认回调组等待结果，客户端需要独立回调组处理响应。
        self.pose_timeout_s = 1.0
        self.pose_confirmed = True
        self.pose_client_group = MutuallyExclusiveCallbackGroup()
        self.set_state_client = self.create_client(
            SetEntityState,
            '/set_entity_state',
            callback_group=self.pose_client_group,
        )

        if self.set_state_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().info(
                'Connected to /set_entity_state.'
            )
        else:
            self.get_logger().warn(
                '/set_entity_state is not ready yet.'
            )

        self.sub = self.create_subscription(
            ChassisCommand,
            '/chassis_command',
            self.command_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.safety_hazard_publisher = self.create_publisher(
            Bool, '/motion_safety/hazard', 10
        )
        self.safety_status_publisher = self.create_publisher(
            String, '/motion_safety/status', 10
        )
        self.safety_stop_event_publisher = self.create_publisher(
            String, '/motion_safety/stop_event', 10
        )

        # 仿真专用服务，不占用真实 PLC 命令编号
        self.stop_service = self.create_service(
            Trigger,
            '/sim_stop',
            self.stop_callback
        )

        self.reset_service = self.create_service(
            Trigger,
            '/sim_reset',
            self.reset_callback
        )

        # 发布虚拟里程计
        self.odom_publisher = self.create_publisher(
            Odometry,
            '/odom',
            10
        )

        # 广播 odom -> base 动态坐标变换
        self.tf_broadcaster = TransformBroadcaster(self)
        self.chassis_pub = self.create_publisher(
            JointState, '/simulation/chassis_joint_states', 1)
        self.trajectory_pub = self.create_publisher(
            JointTrajectory, '/simulation/chassis_trajectory', 1)

        # 无论小车是否运动，都以 30Hz 持续发布 odom 和 TF
        self.odom_timer = self.create_timer(
            1.0 / 30.0,
            self.publish_odom_and_tf
        )

        self.safety_status_timer = self.create_timer(
            0.10,
            self.publish_motion_safety_status
        )

        self.get_logger().info('gazebo_motion_bridge started.')
        self.get_logger().info('Subscribing: /chassis_command')
        self.get_logger().info('Safety interlock: /scan -> direct motion stop')
        self.get_logger().info('Service ready: /sim_stop')
        self.get_logger().info('Service ready: /sim_reset')
        self.get_logger().info(f'Model name: {self.model_name}')

    def scan_callback(self, msg: LaserScan):
        """Cache one complete scan for the authoritative motion gate."""
        if not scan_is_usable(msg):
            return  # Keep the last valid scan and its original expiry.
        clearances = cardinal_clearances_from_scan(
            ranges=msg.ranges,
            angle_min=msg.angle_min,
            angle_increment=msg.angle_increment,
            range_min=msg.range_min,
            range_max=msg.range_max,
            laser_x_m=self.laser_x_m,
            laser_y_m=self.laser_y_m,
            laser_yaw_rad=self.laser_yaw_rad,
            footprint_x_min_m=self.footprint_x_min_m,
            footprint_x_max_m=self.footprint_x_max_m,
            footprint_y_min_m=self.footprint_y_min_m,
            footprint_y_max_m=self.footprint_y_max_m,
            lateral_margin_m=self.safety_lateral_margin_m,
        )
        with self.scan_lock:
            self.latest_clearances = clearances
            self.latest_scan_monotonic = time.monotonic()

        # Do not wait for the 30 Hz worker loop when a fresh scan already
        # proves the active motion unsafe.  Latching here shortens stop latency.
        if self.is_moving and self.active_direction is not None:
            safe, reason, clearance = self.motion_is_safe(
                self.active_direction
            )
            if not safe:
                self.latch_safety_stop(
                    direction=self.active_direction,
                    reason=reason,
                    clearance=clearance,
                )

    def motion_is_safe(self, direction):
        """Return whether the next motion increment is permitted."""
        if not self.safety_stop_enabled:
            return True, 'disabled', None
        now = time.monotonic()
        with self.scan_lock:
            stamp = self.latest_scan_monotonic
            clearance = self.latest_clearances.get(direction)
        if stamp is None or now - stamp > self.safety_scan_timeout_s:
            return False, 'scan_stale', clearance
        if (
            clearance is not None
            and clearance <= self.safety_stop_distance_m
        ):
            return False, 'obstacle', clearance
        return True, 'clear', clearance

    def latch_safety_stop(self, direction, reason, clearance):
        """Latch one fail-safe stop and notify the navigation manager."""
        if self.safety_stop_latched:
            return
        self.safety_stop_latched = True
        self.blocked_direction = direction
        self.last_safety_reason = reason
        self.stop_event.set()
        clearance_text = (
            'none' if clearance is None else f'{clearance:.3f}'
        )
        message = String()
        message.data = (
            f'direction={direction};reason={reason};'
            f'clearance_m={clearance_text}'
        )
        self.safety_stop_event_publisher.publish(message)
        self.get_logger().error(
            'LOW-LEVEL SAFETY STOP: '
            f'direction={direction}, reason={reason}, '
            f'clearance={clearance_text} m, '
            f'limit={self.safety_stop_distance_m:.3f} m.'
        )

    def current_safety_direction(self):
        if self.is_moving and self.active_direction is not None:
            return self.active_direction
        if self.safety_stop_latched:
            return self.blocked_direction
        return None

    def publish_motion_safety_status(self):
        direction = self.current_safety_direction()
        hazard = False
        clearance = None
        reason = 'idle'
        if direction is not None:
            safe, reason, clearance = self.motion_is_safe(direction)
            with self.scan_lock:
                stamp = self.latest_scan_monotonic
            scan_fresh = (
                stamp is not None
                and time.monotonic() - stamp <= self.safety_scan_timeout_s
            )
            hazard = safety_hazard_with_hysteresis(
                clearance_m=clearance,
                stop_distance_m=self.safety_stop_distance_m,
                release_distance_m=self.safety_release_distance_m,
                latched=self.safety_stop_latched,
                reason=self.last_safety_reason if self.safety_stop_latched else reason,
                scan_fresh=scan_fresh,
            )

        hazard_message = Bool()
        hazard_message.data = bool(hazard)
        self.safety_hazard_publisher.publish(hazard_message)

        status = String()
        clearance_text = (
            'none' if clearance is None else f'{clearance:.3f}'
        )
        status.data = (
            f'direction={direction or "none"};'
            f'hazard={1 if hazard else 0};'
            f'clearance_m={clearance_text};'
            f'reason={reason};'
            f'latched={1 if self.safety_stop_latched else 0}'
        )
        self.safety_status_publisher.publish(status)

    def command_callback(self, msg: ChassisCommand):
        cmd = int(msg.cmd)
        value = float(msg.value)

        self.get_logger().info(f'Received cmd={cmd}, value={value}')

        # CMD12：设置纵移距离，单位 mm
        if cmd == 12:
            self.forward_distance_mm = value
            self.get_logger().info(
                f'Set forward distance: {value} mm'
            )
            return

        # CMD13：设置横移钢筋根数
        if cmd == 13:
            self.horizontal_rebar_count = value
            self.get_logger().info(
                f'Set horizontal rebar count: {value}'
            )
            return

        # CMD14：设置纵移速度，单位 mm/s
        if cmd == 14:
            self.forward_speed_mm_s = max(value, 1.0)
            self.get_logger().info(
                f'Set forward speed: {self.forward_speed_mm_s} mm/s'
            )
            return

        # CMD15：设置横移速度，单位 mm/s
        if cmd == 15:
            self.horizontal_speed_mm_s = max(value, 1.0)
            self.get_logger().info(
                f'Set horizontal speed: '
                f'{self.horizontal_speed_mm_s} mm/s'
            )
            return

        # 当前运动尚未结束时，不接受新的运动命令
        if self.is_moving:
            self.get_logger().warn(
                'Robot is moving, ignore new motion command.'
            )
            return

        # CMD10：纵移前进，映射到 Gazebo +Y
        if cmd == 10:
            distance_m = self.forward_distance_mm / 1000.0
            speed_m_s = self.forward_speed_mm_s / 1000.0
            self.start_motion(
                dx=0.0,
                dy=distance_m,
                speed=speed_m_s
            )

        # CMD11：纵移后退，映射到 Gazebo -Y
        elif cmd == 11:
            distance_m = self.forward_distance_mm / 1000.0
            speed_m_s = self.forward_speed_mm_s / 1000.0
            self.start_motion(
                dx=0.0,
                dy=-distance_m,
                speed=speed_m_s
            )

        # CMD8：横移前进，映射到 Gazebo +X
        elif cmd == 8:
            distance_m = (
                self.horizontal_rebar_count
                * self.rebar_pitch_mm
                / 1000.0
            )
            speed_m_s = self.horizontal_speed_mm_s / 1000.0
            self.start_motion(
                dx=distance_m,
                dy=0.0,
                speed=speed_m_s
            )

        # CMD9：横移后退，映射到 Gazebo -X
        elif cmd == 9:
            distance_m = (
                self.horizontal_rebar_count
                * self.rebar_pitch_mm
                / 1000.0
            )
            speed_m_s = self.horizontal_speed_mm_s / 1000.0
            self.start_motion(
                dx=-distance_m,
                dy=0.0,
                speed=speed_m_s
            )

        else:
            self.get_logger().warn(f'Unknown cmd: {cmd}')

    def on_rail(self, x):
        return abs(math.remainder(x - self.initial_x, self.rebar_pitch_mm / 1000)) <= RAIL_TOLERANCE

    def start_motion(self, dx, dy, speed):
        if not all(map(math.isfinite, (dx, dy, speed))) or speed <= 0.:
            self.get_logger().error('Rejected invalid motion distance or speed.')
            return
        if dx > 0.0 and dy == 0.0:
            direction = '+X'
        elif dx < 0.0 and dy == 0.0:
            direction = '-X'
        elif dy > 0.0 and dx == 0.0:
            direction = '+Y'
        elif dy < 0.0 and dx == 0.0:
            direction = '-Y'
        else:
            self.get_logger().error(
                'Rejected non-cardinal motion request.'
            )
            return

        if self.transfer_held and (not dx or not self.on_rail(self.x + dx)):
            self.get_logger().warn(
                'Stopped between rails. Resume laterally to a rail or use /sim_reset.')
            return

        # Every new coverage or detour segment gets the same safety gate.
        self.stop_event.clear()
        self.safety_stop_latched = False
        self.blocked_direction = None
        self.active_direction = direction
        safe, reason, clearance = self.motion_is_safe(direction)
        if not safe:
            self.latch_safety_stop(direction, reason, clearance)
            self.active_direction = None
            return

        self.is_moving = True
        self.motion_worker = threading.Thread(
            target=self.motion_thread,
            args=(dx, dy, speed),
            daemon=True
        )
        self.motion_worker.start()

    def motion_thread(self, dx, dy, speed):
        # 整个运动过程只能由一个线程修改模型位姿
        with self.motion_lock:
            try:
                start_x = self.x
                start_y = self.y

                pitch = self.rebar_pitch_mm / 1000
                # The bypass planner deliberately sends metric segments with
                # fractional endpoints. Only rail-to-rail cycles have this lock.
                grid_transfer = self.transfer_held or (
                    dx != 0. and pitch <= .2 and self.on_rail(start_x) and self.on_rail(start_x + dx)
                )
                if grid_transfer:
                    dx -= math.remainder(start_x - self.initial_x + dx, pitch)
                distance = math.hypot(dx, dy)
                if distance == 0.0 or self.stop_event.is_set():
                    return
                duration = distance / max(speed, 0.001)
                vx, vy = dx / distance * speed, dy / distance * speed
                rate_hz = 30.0
                dt = 1.0 / rate_hz
                path = chassis_path(dx, dy, pitch, self.slide, self.extension,
                                    duration, self.transfer_held)

                self.get_logger().info(
                    f'Start motion: dx={dx:.3f} m, '
                    f'dy={dy:.3f} m, '
                    f'nominal duration={duration:.2f} s'
                )

                for start, end, steps in path:
                    for i in range(steps + 1):
                        # i=0 只检查起点，后续每个增量等待一个周期再检查。
                        if i and self.stop_event.wait(dt):
                            return
                        # Final motion permission lives here: no increment is
                        # applied until a fresh scan proves this direction safe.
                        safe, reason, clearance = self.motion_is_safe(
                            self.active_direction
                        )
                        if not safe:
                            self.latch_safety_stop(
                                self.active_direction, reason, clearance
                            )

                        # 收到 /sim_stop、/sim_reset 或安全互锁后立即退出
                        if self.stop_event.is_set():
                            self.get_logger().warn(
                                'Motion stopped. '
                                f'Current pose: x={self.x:.3f}, '
                                f'y={self.y:.3f}'
                            )
                            return

                        if i == 0:
                            continue
                        sample = end if i == steps else tuple(
                            a + (b - a) * i / steps for a, b in zip(start, end))
                        x, y, slide, extension = sample
                        z = self.initial_z + max(0., extension - FOOT_GAP)
                        next_x, next_y = start_x + x, start_y + y
                        self.pose_confirmed = self.set_gazebo_pose(next_x, next_y, z, self.yaw)
                        if not self.pose_confirmed:
                            self.get_logger().error(
                                'Motion aborted: Gazebo did not confirm the requested pose.'
                            )
                            return
                        with self.pose_lock:
                            self.x, self.y, self.z = next_x, next_y, z
                            self.slide, self.extension = slide, extension
                            self.transfer_held = (
                                grid_transfer and extension == STROKE and not self.on_rail(next_x)
                            )
                            # The coverage executor requires a nonzero step velocity
                            # until the final landing and slide return are complete.
                            self.current_vx, self.current_vy = vx, vy

                self.get_logger().info(
                    'Motion finished. '
                    f'Current pose: x={self.x:.3f}, '
                    f'y={self.y:.3f}'
                )

            finally:
                # 正常结束、停止或发生异常时，都恢复空闲状态
                with self.pose_lock:
                    self.current_vx = 0.0
                    self.current_vy = 0.0
                self.active_direction = None
                self.is_moving = False

    def stop_callback(self, request, response):
        del request

        self.stop_event.set()
        # Commands share this service's callback group. Gazebo pose replies
        # have their own group so an in-flight increment can finish here.
        worker = self.motion_worker
        if worker is not None:
            worker.join(timeout=self.pose_timeout_s + 0.5)
        if self.is_moving or (worker is not None and worker.is_alive()):
            response.success = False
            response.message = 'Timed out waiting for motion to stop.'
        elif not self.pose_confirmed:
            response.success = False
            response.message = 'Motion stopped but Gazebo pose is unconfirmed. Check /sim_reset.'
        else:
            self.publish_odom_and_tf()
            response.success = True
            response.message = 'Motion stopped at the last confirmed pose.'
        return response

    def reset_callback(self, request, response):
        del request

        self.get_logger().warn(
            'Received /sim_reset request.'
        )

        # 如果小车正在运动，先通知运动线程退出
        self.stop_event.set()

        # 等运动线程退出后再设置初始位姿，
        # 避免运动线程重新覆盖复位位置
        with self.motion_lock:
            initial = (self.initial_x, self.initial_y, self.initial_z, self.initial_yaw)
            self.pose_confirmed = self.set_gazebo_pose(*initial)
            if not self.pose_confirmed:
                response.success = False
                response.message = 'Reset failed: Gazebo did not confirm the initial pose.'
                self.get_logger().error(response.message)
                return response
            with self.pose_lock:
                self.x, self.y, self.z, self.yaw = initial
                self.slide = self.extension = 0.0
                self.transfer_held = False
                self.current_vx = 0.0
                self.current_vy = 0.0
            self.active_direction = None
            self.safety_stop_latched = False
            self.blocked_direction = None

        response.success = True
        response.message = (
            'Robot reset to initial pose: '
            f'x={self.x:.3f}, y={self.y:.3f}, z={self.z:.3f}'
        )

        self.get_logger().info(response.message)

        return response

    def publish_odom_and_tf(self):
        """发布相对于仿真初始位置的虚拟里程计和 TF。"""
        stamp = self.get_clock().now().to_msg()

        # Gazebo 中的初始位置作为 odom 原点
        with self.pose_lock:
            odom_x = self.x - self.initial_x
            odom_y = self.y - self.initial_y
            odom_yaw = self.yaw - self.initial_yaw
            z, slide, extension = self.z, self.slide, self.extension
            vx, vy = self.current_vx, self.current_vy

        quaternion_z = math.sin(odom_yaw / 2.0)
        quaternion_w = math.cos(odom_yaw / 2.0)

        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame

        odom_msg.pose.pose.position.x = float(odom_x)
        odom_msg.pose.pose.position.y = float(odom_y)
        odom_msg.pose.pose.position.z = 0.0

        odom_msg.pose.pose.orientation.x = 0.0
        odom_msg.pose.pose.orientation.y = 0.0
        odom_msg.pose.pose.orientation.z = quaternion_z
        odom_msg.pose.pose.orientation.w = quaternion_w

        odom_msg.twist.twist.linear.x = float(vx)
        odom_msg.twist.twist.linear.y = float(vy)
        odom_msg.twist.twist.linear.z = 0.0
        odom_msg.twist.twist.angular.z = 0.0

        self.odom_publisher.publish(odom_msg)

        # Keep odometry planar. Only the body and its children rise on the feet.
        body = TransformStamped()
        body.header.stamp = stamp
        body.header.frame_id = self.base_frame
        body.child_frame_id = 'base'
        body.transform.translation.z = z
        body.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(body)

        short, long = -odom_y / ROLL_RADIUS, -odom_y / 0.025
        joints = JointState()
        joints.header.stamp = stamp
        joints.name = CHASSIS_JOINTS
        joints.position = [short, long, short, long, slide, extension]
        self.chassis_pub.publish(joints)
        # Stream only the latest confirmed sample. A stop cannot leave a
        # queued trajectory executing after the cart has stopped.
        trajectory = JointTrajectory()
        # Gazebo needs an actual reference link to hold fixed during the update.
        trajectory.header.frame_id = 'base'
        trajectory.joint_names = CHASSIS_JOINTS
        point = JointTrajectoryPoint()
        point.positions = joints.position
        point.time_from_start.nanosec = 1_000_000
        trajectory.points = [point]
        self.trajectory_pub.publish(trajectory)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame

        transform.transform.translation.x = float(odom_x)
        transform.transform.translation.y = float(odom_y)
        transform.transform.translation.z = 0.0

        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = quaternion_z
        transform.transform.rotation.w = quaternion_w

        self.tf_broadcaster.sendTransform(transform)

    def set_gazebo_pose(self, x, y, z, yaw):
        if not self.set_state_client.service_is_ready():
            self.get_logger().warn('/set_entity_state service is unavailable.')
            return False

        request = SetEntityState.Request()

        request.state.name = self.model_name
        request.state.reference_frame = 'world'

        request.state.pose.position.x = float(x)
        request.state.pose.position.y = float(y)
        request.state.pose.position.z = float(z)

        # yaw 转四元数；当前 roll 和 pitch 均为 0
        request.state.pose.orientation.x = 0.0
        request.state.pose.orientation.y = 0.0
        request.state.pose.orientation.z = math.sin(yaw / 2.0)
        request.state.pose.orientation.w = math.cos(yaw / 2.0)

        # 明确将模型速度设置为 0
        request.state.twist.linear.x = 0.0
        request.state.twist.linear.y = 0.0
        request.state.twist.linear.z = 0.0
        request.state.twist.angular.x = 0.0
        request.state.twist.angular.y = 0.0
        request.state.twist.angular.z = 0.0

        try:
            future = self.set_state_client.call_async(request)
            finished = threading.Event()
            future.add_done_callback(lambda _: finished.set())
            if not finished.wait(self.pose_timeout_s):
                # 仅取消本地等待，超时不能说明 Gazebo 是否执行了请求。
                future.cancel()
                self.get_logger().warn(
                    'Timed out while setting Gazebo entity state. Pose is unconfirmed.'
                )
                return False
            response = future.result()
        except Exception as error:
            self.get_logger().error(
                f'SetEntityState call failed: {error}'
            )
            return False

        if response is None or not response.success:
            self.get_logger().warn(
                'Gazebo rejected the entity state request.'
            )
            return False

        return True


def main(args=None):
    rclpy.init(args=args)

    node = GazeboMotionBridge()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop_event.set()
        executor.shutdown()
        if node.motion_worker is not None:
            # 等待最后一次位姿回执或超时，避免销毁工作线程仍在使用的客户端。
            node.stop_event.set()
            node.motion_worker.join()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
