"""ROS 2 coordinator for laser safety and orthogonal detours."""

from dataclasses import dataclass
import math
import time
from typing import List, Optional, Tuple

import rclpy
from robot_interfaces.msg import ChassisCommand
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from robot_navigation.detour_planner import (
    AxisSegment,
    DetourPlan,
    make_axis_segment,
    plan_return_detour,
)
from robot_navigation.boundary_detour import (
    boundary_path_is_clear,
    build_boundary_detour_candidates,
    build_lateral_first_escape_candidates,
    find_blocking_obstacle_bounds,
)
from robot_navigation.geometry import (
    FootprintBounds,
    swept_bounds,
)
from robot_navigation.grid import (
    LocalGrid,
    inflate_obstacles,
    mark_occlusion_shadow,
    mark_footprint_free,
)
from robot_navigation.planning_worker import PlanningWorker
from robot_navigation.stop_deadline import StopDeadline
from robot_navigation.manager_core import (
    Action,
    ManagerState,
    ObstacleManagerCore,
    parse_coverage_state,
)
from robot_navigation.observed_space import ObservedSpace
from robot_navigation.scan_utils import normalize_laser_range
from robot_navigation.scan_geometry import (
    finite_hit_points_base,
    scan_to_base_rays,
    observed_space_update_due,
)
from robot_navigation.safety import (
    assess_directional_hazard,
    select_motion_direction,
)

Point2D = Tuple[float, float]


@dataclass(frozen=True)
class ScanRay:
    """One transformed laser ray in odom coordinates."""

    origin: Point2D
    endpoint: Point2D
    hit: bool


def _yaw_from_quaternion(quaternion) -> float:
    sin_yaw = 2.0 * (
        quaternion.w * quaternion.z
        + quaternion.x * quaternion.y
    )
    cos_yaw = 1.0 - 2.0 * (
        quaternion.y * quaternion.y
        + quaternion.z * quaternion.z
    )
    return math.atan2(sin_yaw, cos_yaw)


def _transform_point(point: Point2D, transform) -> Point2D:
    yaw = _yaw_from_quaternion(transform.transform.rotation)
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    x, y = point
    return (
        transform.transform.translation.x + cosine * x - sine * y,
        transform.transform.translation.y + sine * x + cosine * y,
    )


def _path_segment(message: Path) -> Optional[AxisSegment]:
    if len(message.poses) < 2:
        return None
    first = message.poses[0].pose.position
    last = message.poses[-1].pose.position
    return make_axis_segment(
        (float(first.x), float(first.y)),
        (float(last.x), float(last.y)),
    )


class DetourManagerNode(Node):
    """Stop, wait, plan, replan, and return to the coverage route."""

    def __init__(self) -> None:
        super().__init__('detour_manager')
        self._declare_parameters()
        self._read_parameters()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=False,
        )

        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.scan_subscription = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            qos_profile_sensor_data,
        )
        self.odom_subscription = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            1,
        )
        self.chassis_command_subscription = self.create_subscription(
            ChassisCommand,
            '/chassis_command',
            self.chassis_command_callback,
            10,
        )
        self.motion_safety_hazard_subscription = self.create_subscription(
            Bool,
            '/motion_safety/hazard',
            self.motion_safety_hazard_callback,
            10,
        )
        self.motion_safety_stop_subscription = self.create_subscription(
            String,
            '/motion_safety/stop_event',
            self.motion_safety_stop_callback,
            10,
        )
        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            self.map_topic,
            self.map_callback,
            map_qos,
        )
        self.coverage_state_subscription = self.create_subscription(
            String,
            self.coverage_state_topic,
            self.coverage_state_callback,
            state_qos,
        )
        self.active_segment_subscription = self.create_subscription(
            Path,
            self.active_segment_topic,
            self.active_segment_callback,
            state_qos,
        )
        self.original_segment_subscription = self.create_subscription(
            Path,
            self.original_segment_topic,
            self.original_segment_callback,
            state_qos,
        )

        self.detour_path_publisher = self.create_publisher(
            Path,
            self.detour_path_topic,
            10,
        )
        self.state_publisher = self.create_publisher(
            String,
            '/robot_navigation/state',
            state_qos,
        )
        grid_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.grid_publisher = self.create_publisher(
            OccupancyGrid,
            '/robot_navigation/local_grid',
            grid_qos,
        )
        self.footprint_publisher = self.create_publisher(
            PolygonStamped,
            '/robot_navigation/footprint',
            state_qos,
        )
        self.safety_corridor_publisher = self.create_publisher(
            PolygonStamped,
            '/robot_navigation/safety_corridor',
            state_qos,
        )
        self.safety_status_publisher = self.create_publisher(
            String,
            '/robot_navigation/safety_status',
            state_qos,
        )

        self.pause_client = self.create_client(
            Trigger,
            '/coverage_pause',
        )
        self.resume_client = self.create_client(
            Trigger,
            '/coverage_resume',
        )
        # Safety-critical simulation stop goes directly to the motion bridge.
        # Coverage pause is still requested in parallel so task state remains
        # coherent, but an executor/service delay cannot postpone braking.
        self.sim_stop_client = self.create_client(
            Trigger,
            '/sim_stop',
        )

        self.core = ObstacleManagerCore(
            wait_timeout_s=self.obstacle_wait_timeout_s,
            clear_confirm_s=self.clear_confirm_duration_s,
            replan_retry_s=self.replan_retry_s,
            detour_accept_timeout_s=self.detour_accept_timeout_s,
        )
        self.coverage_state = 'WAITING_FOR_ODOM'
        self.active_source = 'coverage'
        self.active_segment: Optional[AxisSegment] = None
        self.original_segment: Optional[AxisSegment] = None
        self.preferred_return_point: Optional[Point2D] = None
        self.latest_map: Optional[OccupancyGrid] = None
        self.scan_rays: Tuple[ScanRay, ...] = ()
        self.obstacle_points: Tuple[Point2D, ...] = ()
        # Separate base-frame hit cloud for immediate stopping.  Planning
        # continues to use odom points, so safety does not depend on SLAM or
        # dynamic odom/map transforms.
        self.safety_obstacle_points_base: Tuple[Point2D, ...] = ()
        self.last_commanded_direction: Optional[str] = None
        self.last_safety_direction: Optional[str] = None
        self.observed_space = ObservedSpace(self.grid_resolution_m)
        self.last_scan_time_s: Optional[float] = None
        self.low_level_hazard = False
        self.last_low_level_hazard_time_s: Optional[float] = None
        self.last_low_level_stop_event = ''
        self.last_memory_prune_s: Optional[float] = None
        self.last_observed_space_update_wall_s: Optional[float] = None
        self.odom_x_m = 0.0
        self.odom_y_m = 0.0
        self.velocity_x_m_s = 0.0
        self.velocity_y_m_s = 0.0
        self.have_odom = False
        self.pending_pause = None
        self.pending_resume = None
        self.pending_emergency_stop = None

        # 障碍停车后确定性进入绕障，不再依赖 hazard 状态抖动。
        # Every physical obstacle stop gets exactly one fixed deadline.
        self.stop_deadline = StopDeadline()
        # One latch per commanded motion attempt. It prevents the same
        # stopped pose from being counted again immediately after a detour
        # path is published, before the next chassis command actually starts.
        self.obstacle_stop_cycle_active = False
        self.stop_event_number = 0

        self.astar_worker = PlanningWorker()

        # Keep the periodic callback on the node clock so /odom and /scan
        # callbacks remain fairly scheduled when Gazebo runs slower than wall
        # time.  The five-second obstacle deadline itself is still measured
        # with time.monotonic(), so the user-facing wait remains real time.
        self.timer = self.create_timer(
            1.0 / self.safety_check_frequency_hz,
            self.safety_timer_callback,
        )
        self.local_grid_timer = self.create_timer(
            1.0 / self.local_grid_publish_frequency_hz,
            self.publish_local_grid,
        )
        self.last_hazard_clearance_m: Optional[float] = None
        self.last_hazard_lookahead_m = 0.0
        self.last_hazard_log_s: Optional[float] = None
        self.publish_footprint()
        self.get_logger().info(
            'Robot detour manager started with filtered /scan.'
        )

    def _declare_parameters(self) -> None:
        defaults = {
            'scan_topic': '/scan',
            'odom_topic': '/odom',
            'map_topic': '/map',
            'coverage_state_topic': '/coverage_state',
            'active_segment_topic': '/coverage_active_segment',
            'original_segment_topic': '/coverage_original_segment',
            'detour_path_topic': '/detour_path',
            'odom_frame': 'odom',
            'map_frame': 'map',
            'base_frame': 'base_footprint',
            'grid_resolution_m': 0.05,
            'local_window_sizes_m': [6.0, 10.0, 14.0],
            'unknown_is_blocked': False,
            'occupied_threshold': 65,
            'free_threshold': 25,
            'footprint_x_min_m': -0.3379,
            'footprint_x_max_m': 0.7447,
            'footprint_y_min_m': -0.3325,
            'footprint_y_max_m': 0.3325,
            'dynamic_extra_margin_m': 0.10,
            'obstacle_detection_distance_m': 0.10,
            'reaction_time_s': 0.0,
            'assumed_deceleration_m_s2': 0.40,
            'stop_buffer_m': 0.0,
            'dynamic_obstacle_shadow_m': 0.30,
            'local_grid_display_size_m': 6.0,
            'local_grid_publish_frequency_hz': 1.0,
            'observed_space_update_frequency_hz': 2.0,
            'obstacle_wait_timeout_s': 5.0,
            'clear_confirm_duration_s': 1.0,
            'scan_timeout_s': 0.5,
            'replan_retry_s': 0.20,
            'astar_time_budget_s': 0.50,
            'detour_accept_timeout_s': 1.5,
            'return_search_step_m': 0.10,
            'return_clearance_m': 0.10,
            'robot_stopped_velocity_tolerance_m_s': 0.005,
            'maximum_laser_range_m': 8.0,
            'laser_x_m': -0.14,
            'laser_y_m': 0.0,
            'laser_yaw_rad': 1.57079632679,
            'motion_safety_timeout_s': 0.5,
            'safety_check_frequency_hz': 20.0,
            'boundary_detour_enabled': True,
            'boundary_cluster_gap_m': 0.20,
            'boundary_corridor_margin_m': 0.10,
            'boundary_clearance_m': 0.10,
            'boundary_hidden_extent_m': 0.30,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _read_parameters(self) -> None:
        for name in (
            'scan_topic', 'odom_topic', 'map_topic',
            'coverage_state_topic', 'active_segment_topic',
            'original_segment_topic', 'detour_path_topic',
            'odom_frame', 'map_frame', 'base_frame',
        ):
            setattr(self, name, str(self.get_parameter(name).value))

        for name in (
            'grid_resolution_m', 'footprint_x_min_m',
            'footprint_x_max_m', 'footprint_y_min_m',
            'footprint_y_max_m', 'dynamic_extra_margin_m',
            'obstacle_detection_distance_m',
            'reaction_time_s', 'assumed_deceleration_m_s2',
            'stop_buffer_m', 'dynamic_obstacle_shadow_m',
            'local_grid_display_size_m',
            'local_grid_publish_frequency_hz',
            'observed_space_update_frequency_hz',
            'obstacle_wait_timeout_s',
            'clear_confirm_duration_s', 'scan_timeout_s',
            'replan_retry_s', 'astar_time_budget_s', 'detour_accept_timeout_s',
            'return_search_step_m',
            'return_clearance_m',
            'robot_stopped_velocity_tolerance_m_s',
            'maximum_laser_range_m',
            'laser_x_m', 'laser_y_m', 'laser_yaw_rad',
            'motion_safety_timeout_s',
            'safety_check_frequency_hz',
            'boundary_cluster_gap_m',
            'boundary_corridor_margin_m',
            'boundary_clearance_m',
            'boundary_hidden_extent_m',
        ):
            setattr(self, name, float(self.get_parameter(name).value))

        self.local_window_sizes_m = tuple(
            float(value)
            for value in self.get_parameter(
                'local_window_sizes_m'
            ).value
        )
        self.unknown_is_blocked = bool(
            self.get_parameter('unknown_is_blocked').value
        )
        self.boundary_detour_enabled = bool(
            self.get_parameter('boundary_detour_enabled').value
        )
        self.occupied_threshold = int(
            self.get_parameter('occupied_threshold').value
        )
        self.free_threshold = int(
            self.get_parameter('free_threshold').value
        )
        self.base_footprint = FootprintBounds(
            self.footprint_x_min_m,
            self.footprint_x_max_m,
            self.footprint_y_min_m,
            self.footprint_y_max_m,
        )
        self.planning_footprint = self.base_footprint.expanded(
            self.dynamic_extra_margin_m
        )
        self.validate_safety_parameters()

    def validate_safety_parameters(self) -> None:
        """Reject unsafe or nonsensical safety configuration at startup."""
        positive = {
            'grid_resolution_m': self.grid_resolution_m,
            'local_grid_display_size_m': self.local_grid_display_size_m,
            'local_grid_publish_frequency_hz': (
                self.local_grid_publish_frequency_hz
            ),
            'observed_space_update_frequency_hz': (
                self.observed_space_update_frequency_hz
            ),
            'obstacle_wait_timeout_s': self.obstacle_wait_timeout_s,
            'clear_confirm_duration_s': self.clear_confirm_duration_s,
            'scan_timeout_s': self.scan_timeout_s,
            'replan_retry_s': self.replan_retry_s,
            'detour_accept_timeout_s': self.detour_accept_timeout_s,
            'return_search_step_m': self.return_search_step_m,
            'assumed_deceleration_m_s2': self.assumed_deceleration_m_s2,
            'maximum_laser_range_m': self.maximum_laser_range_m,
            'motion_safety_timeout_s': self.motion_safety_timeout_s,
            'safety_check_frequency_hz': self.safety_check_frequency_hz,
            'boundary_cluster_gap_m': self.boundary_cluster_gap_m,
        }
        for name, value in positive.items():
            if value <= 0.0:
                raise ValueError(f'{name} must be greater than zero')
        non_negative = {
            'dynamic_extra_margin_m': self.dynamic_extra_margin_m,
            'obstacle_detection_distance_m': (
                self.obstacle_detection_distance_m
            ),
            'reaction_time_s': self.reaction_time_s,
            'stop_buffer_m': self.stop_buffer_m,
            'dynamic_obstacle_shadow_m': self.dynamic_obstacle_shadow_m,
            'return_clearance_m': self.return_clearance_m,
            'robot_stopped_velocity_tolerance_m_s': (
                self.robot_stopped_velocity_tolerance_m_s
            ),
            'boundary_corridor_margin_m': self.boundary_corridor_margin_m,
            'boundary_clearance_m': self.boundary_clearance_m,
            'boundary_hidden_extent_m': self.boundary_hidden_extent_m,
        }
        for name, value in non_negative.items():
            if value < 0.0:
                raise ValueError(f'{name} must be non-negative')
        if not self.local_window_sizes_m:
            raise ValueError('local_window_sizes_m must not be empty')
        if any(size <= 0.0 for size in self.local_window_sizes_m):
            raise ValueError(
                'all local_window_sizes_m values must be greater than zero'
            )

    def now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds / 1_000_000_000.0

    def odom_callback(self, message: Odometry) -> None:
        self.odom_x_m = float(message.pose.pose.position.x)
        self.odom_y_m = float(message.pose.pose.position.y)
        self.velocity_x_m_s = float(message.twist.twist.linear.x)
        self.velocity_y_m_s = float(message.twist.twist.linear.y)
        self.have_odom = True

    def map_callback(self, message: OccupancyGrid) -> None:
        self.latest_map = message

    def chassis_command_callback(self, message: ChassisCommand) -> None:
        """Track the actuator-level cardinal direction for safety."""
        direction_by_command = {
            8: '+X',
            9: '-X',
            10: '+Y',
            11: '-Y',
        }
        direction = direction_by_command.get(int(message.cmd))
        if direction is not None:
            self.last_commanded_direction = direction

            # A new cardinal motion command starts a new physical motion
            # attempt.  Only then may a later zero-speed hazard count as a
            # new obstacle stop.  Do not reset while the current 5 s wait is
            # still active.
            if self.stop_deadline.deadline_s is None:
                self.obstacle_stop_cycle_active = False

    def motion_safety_hazard_callback(
        self,
        message: Bool,
    ) -> None:
        """Track hazard only; never restart the obstacle wait timer."""

        self.low_level_hazard = bool(message.data)
        self.last_low_level_hazard_time_s = self.now_seconds()

    def arm_physical_obstacle_stop(
        self,
        source: str,
    ) -> None:
        """Start exactly one fixed wait for one commanded motion stop."""

        # stop_event and the safety timer are redundant detectors for the
        # SAME physical stop. Whichever arrives first wins; the other must not
        # create another five-second cycle. Periodic status is deliberately not
        # consumed here because queued samples have no timestamp and can be stale.
        if self.obstacle_stop_cycle_active:
            return

        deadline_now_s = time.monotonic()
        ros_now_s = self.now_seconds()

        if not self.stop_deadline.arm(
            now_s=deadline_now_s,
            wait_s=self.obstacle_wait_timeout_s,
        ):
            return

        self.obstacle_stop_cycle_active = True
        self.stop_event_number += 1

        # Do not wait for the old state machine to eventually move from
        # PAUSE_REQUESTED to WAITING_FOR_CLEAR.  The physical stop itself is
        # authoritative.
        self.core.state = ManagerState.PAUSE_REQUESTED

        self.get_logger().warning(
            f'STOP_DETECTED stop=#{self.stop_event_number}; '
            f'source={source}; sim_time={ros_now_s:.3f}; '
            f'wall_time={deadline_now_s:.3f}; '
            f'wait={self.obstacle_wait_timeout_s:.1f}s.'
        )

        if self.coverage_state != 'PAUSED':
            self.request_pause()


    def motion_safety_stop_callback(
        self,
        message: String,
    ) -> None:
        """One-shot physical stop notification."""

        self.last_low_level_stop_event = str(message.data)

        if 'reason=obstacle' in self.last_low_level_stop_event:
            self.arm_physical_obstacle_stop(
                'stop_event'
            )


    def low_level_hazard_is_fresh(self, now_s: float) -> bool:
        return (
            self.last_low_level_hazard_time_s is not None
            and now_s - self.last_low_level_hazard_time_s
            <= self.motion_safety_timeout_s
        )

    def coverage_state_callback(self, message: String) -> None:
        try:
            state, source = parse_coverage_state(message.data)
        except ValueError as error:
            self.get_logger().error(str(error))
            return
        previous_source = self.active_source
        self.coverage_state = state
        self.active_source = source
        if previous_source == 'detour' and source == 'coverage':
            self.preferred_return_point = None

    def active_segment_callback(self, message: Path) -> None:
        self.active_segment = _path_segment(message)

    def original_segment_callback(self, message: Path) -> None:
        self.original_segment = _path_segment(message)

    def scan_callback(self, message: LaserScan) -> None:
        """Build safety/planning observations from the verified fixed mount.

        The chassis never rotates, so LaserScan can be converted into
        base_footprint and odom using the known rigid lidar pose and current
        odom translation.  This removes scan TF timing from obstacle handling.
        """
        base_obstacles = finite_hit_points_base(
            ranges=message.ranges,
            angle_min=message.angle_min,
            angle_increment=message.angle_increment,
            range_min=message.range_min,
            range_max=message.range_max,
            laser_x_m=self.laser_x_m,
            laser_y_m=self.laser_y_m,
            laser_yaw_rad=self.laser_yaw_rad,
        )
        self.safety_obstacle_points_base = tuple(base_obstacles)
        now_s = self.now_seconds()
        self.last_scan_time_s = now_s

        if not self.have_odom:
            return

        fixed_rays = scan_to_base_rays(
            ranges=message.ranges,
            angle_min=message.angle_min,
            angle_increment=message.angle_increment,
            range_min=message.range_min,
            sensor_range_max_m=message.range_max,
            configured_range_max_m=self.maximum_laser_range_m,
            laser_x_m=self.laser_x_m,
            laser_y_m=self.laser_y_m,
            laser_yaw_rad=self.laser_yaw_rad,
            odom_x_m=self.odom_x_m,
            odom_y_m=self.odom_y_m,
        )
        rays = [
            ScanRay(ray.origin, ray.endpoint, ray.hit)
            for ray in fixed_rays
        ]
        obstacles = [ray.endpoint for ray in rays if ray.hit]

        # Safety/planning clouds stay current on every scan.  Persistent
        # free-space memory is much more expensive (hundreds of Bresenham
        # traces per frame), so throttle only that bookkeeping.  This keeps
        # /odom callbacks responsive in the default mutually-exclusive group.
        memory_now_s = time.monotonic()
        if observed_space_update_due(
            last_update_wall_s=self.last_observed_space_update_wall_s,
            now_wall_s=memory_now_s,
            update_frequency_hz=self.observed_space_update_frequency_hz,
        ):
            for ray in rays:
                self.observed_space.mark_ray(
                    ray.origin, ray.endpoint, ray.hit
                )
            max_window = max(self.local_window_sizes_m)
            self.observed_space.prune(
                center=(self.odom_x_m, self.odom_y_m),
                half_size_m=max_window * 0.75,
            )
            self.last_observed_space_update_wall_s = memory_now_s

        self.scan_rays = tuple(rays)
        self.obstacle_points = tuple(obstacles)

    def scan_is_fresh(self, now_s: float) -> bool:
        return (
            self.last_scan_time_s is not None
            and now_s - self.last_scan_time_s <= self.scan_timeout_s
        )

    def robot_is_stopped(self) -> bool:
        tolerance = self.robot_stopped_velocity_tolerance_m_s
        return (
            abs(self.velocity_x_m_s) <= tolerance
            and abs(self.velocity_y_m_s) <= tolerance
        )

    def current_hazard(self) -> bool:
        """Return immediate base-frame stop status for the real motion axis."""
        if not self.have_odom:
            return False

        segment_direction = (
            None if self.active_segment is None
            else self.active_segment.direction
        )
        direction = select_motion_direction(
            velocity_x_m_s=self.velocity_x_m_s,
            velocity_y_m_s=self.velocity_y_m_s,
            velocity_tolerance_m_s=(
                self.robot_stopped_velocity_tolerance_m_s
            ),
            commanded_direction=self.last_commanded_direction,
            segment_direction=segment_direction,
        )
        self.last_safety_direction = direction

        # Simultaneous X/Y motion is forbidden.  If odometry reports it while
        # the task is moving, fail safe instead of selecting one axis.
        x_active = (
            abs(self.velocity_x_m_s)
            > self.robot_stopped_velocity_tolerance_m_s
        )
        y_active = (
            abs(self.velocity_y_m_s)
            > self.robot_stopped_velocity_tolerance_m_s
        )
        if x_active and y_active:
            self.last_hazard_clearance_m = 0.0
            self.last_hazard_lookahead_m = 0.0
            return True

        if direction is None:
            self.last_hazard_clearance_m = None
            self.last_hazard_lookahead_m = 0.0
            # A moving task without a known cardinal direction is unsafe.
            return self.coverage_state == 'WAITING_FOR_TARGET'

        speed = (
            abs(self.velocity_x_m_s)
            if direction in ('+X', '-X')
            else abs(self.velocity_y_m_s)
        )
        assessment = assess_directional_hazard(
            obstacles_base=self.safety_obstacle_points_base,
            direction=direction,
            footprint=self.planning_footprint,
            speed_m_s=speed,
            minimum_lookahead_m=self.obstacle_detection_distance_m,
            reaction_time_s=self.reaction_time_s,
            deceleration_m_s2=self.assumed_deceleration_m_s2,
            stop_buffer_m=self.stop_buffer_m,
        )
        self.last_hazard_clearance_m = assessment.clearance_m
        self.last_hazard_lookahead_m = assessment.lookahead_m
        return assessment.hazard

    def safety_timer_callback(self) -> None:
        now_s = self.now_seconds()
        deadline_now_s = time.monotonic()
        scan_fresh = self.scan_is_fresh(now_s)

        # Background A* never blocks this 20 Hz safety callback.
        if self.poll_astar_plan(now_s):
            self.publish_state()
            self.publish_safety_status(
                scan_fresh,
                self.low_level_hazard,
            )
            self.publish_safety_corridor()
            return

        # --------------------------------------------------
        # Observe current hazard state for diagnostics and deadline clearing.
        # A physical stop cycle is started only by the low-level stop_event.
        # This prevents stale/lagging odom plus a still-visible obstacle from
        # manufacturing a second stop while an accepted detour is moving.
        # --------------------------------------------------
        local_hazard = (
            self.current_hazard()
            if scan_fresh
            else False
        )

        low_level_fresh = (
            self.low_level_hazard_is_fresh(now_s)
        )

        hazard = (
            self.low_level_hazard
            if low_level_fresh
            else local_hazard
        )

        if low_level_fresh and self.low_level_hazard:
            hazard = True

        # If the obstacle really clears before the deadline, cancel this
        # detour wait from the SAME timer that owns hazard arbitration.
        # This avoids a stale periodic status message cancelling a valid stop.
        if (
            self.stop_deadline.deadline_s is not None
            and scan_fresh
            and not hazard
        ):
            self.stop_deadline.clear()
            self.get_logger().info(
                'OBSTACLE_CLEARED_BEFORE_DEADLINE; '
                'returning to normal clear-confirm/resume logic.'
            )

        # --------------------------------------------------
        # Deterministic physical-stop deadline.
        #
        # The timer starts when the low-level motion layer physically
        # stops.  PAUSED / PAUSE_REQUESTED / hazard messages are NOT
        # allowed to restart the five-second wait.
        # --------------------------------------------------
        if self.stop_deadline.deadline_s is not None:

            # Keep requesting pause, but NEVER restart the timer.
            if self.coverage_state != 'PAUSED':
                self.request_pause()

            # Before deadline: remain safely stopped.
            if not self.stop_deadline.due(deadline_now_s):
                self.publish_state()
                self.publish_safety_status(
                    scan_fresh,
                    True,
                )
                self.publish_safety_corridor()
                return

            # Deadline has already expired.
            # From here onward there is NO second five-second wait.
            if not scan_fresh:
                self.get_logger().warning(
                    'Obstacle wait expired but scan is stale; '
                    'holding stop until the next fresh scan.'
                )
                self.publish_state()
                self.publish_safety_status(
                    scan_fresh,
                    True,
                )
                self.publish_safety_corridor()
                return

            if not self.robot_is_stopped():
                self.request_emergency_stop()

                self.get_logger().warning(
                    'Obstacle wait expired but odom is not zero; '
                    'holding stop until zero velocity is confirmed.'
                )

                self.publish_state()
                self.publish_safety_status(
                    scan_fresh,
                    True,
                )
                self.publish_safety_corridor()
                return

            # Consume the deadline BEFORE planning.
            # Planning failure/A* retry must never create another 5 s wait.
            self.stop_deadline.clear()

            self.core.state = ManagerState.PLANNING

            self.get_logger().warning(
                f'DEADLINE_DUE stop=#{self.stop_event_number}; '
                f'sim_time={now_s:.3f}; '
                f'wall_time={deadline_now_s:.3f} -> PLANNING.'
            )

            self.execute_plan(now_s)

            self.publish_state()
            self.publish_safety_status(
                scan_fresh,
                True,
            )
            self.publish_safety_corridor()
            return

        # --------------------------------------------------
        # 正常实时安全逻辑
        # --------------------------------------------------
        if (
            hazard
            and (
                self.last_hazard_log_s is None
                or now_s - self.last_hazard_log_s >= 1.0
            )
        ):
            clearance = self.last_hazard_clearance_m
            clearance_text = (
                'unknown'
                if clearance is None
                else f'{clearance:.3f} m'
            )

            self.get_logger().warning(
                'Obstacle inside safety envelope: '
                f'clearance={clearance_text}, '
                f'lookahead='
                f'{self.last_hazard_lookahead_m:.3f} m.'
            )

            self.last_hazard_log_s = now_s

        actions = self.core.update(
            now_s=now_s,
            coverage_state=self.coverage_state,
            active_source=self.active_source,
            hazard=hazard,
            scan_fresh=scan_fresh,
            robot_stopped=self.robot_is_stopped(),
        )

        for action in actions:

            if action is Action.REQUEST_PAUSE:
                self.request_emergency_stop()
                self.request_pause()

            elif action is Action.REQUEST_RESUME:
                self.request_resume()

            elif action is Action.REQUEST_PLAN:
                self.execute_plan(now_s)

        self.publish_state()
        self.publish_safety_status(
            scan_fresh, hazard
        )
        self.publish_safety_corridor()

    def request_emergency_stop(self) -> None:
        """Stop Gazebo motion immediately, independent of task services."""
        if self.pending_emergency_stop is not None:
            return
        if not self.sim_stop_client.service_is_ready():
            self.get_logger().error(
                '/sim_stop is unavailable for direct safety braking.'
            )
            return
        self.pending_emergency_stop = self.sim_stop_client.call_async(
            Trigger.Request()
        )
        self.pending_emergency_stop.add_done_callback(
            self.emergency_stop_result_callback
        )

    def emergency_stop_result_callback(self, future) -> None:
        self.pending_emergency_stop = None
        try:
            result = future.result()
        except Exception as error:
            self.get_logger().error(
                f'Direct /sim_stop safety call failed: {error}'
            )
            return
        if not result.success:
            self.get_logger().error(
                f'Direct /sim_stop safety call rejected: {result.message}'
            )

    def request_pause(self) -> None:
        if self.pending_pause is not None:
            return
        if not self.pause_client.service_is_ready():
            self.get_logger().error('/coverage_pause is unavailable.')
            self.core.pause_request_failed()
            return
        self.pending_pause = self.pause_client.call_async(
            Trigger.Request()
        )
        self.pending_pause.add_done_callback(
            self.pause_result_callback
        )

    def pause_result_callback(self, future) -> None:
        self.pending_pause = None
        try:
            result = future.result()
        except Exception as error:
            self.get_logger().error(f'Coverage pause failed: {error}')
            self.core.pause_request_failed()
            return
        if not result.success:
            self.get_logger().error(result.message)
            self.core.pause_request_failed()

    def request_resume(self) -> None:
        if self.pending_resume is not None:
            return
        if not self.resume_client.service_is_ready():
            self.get_logger().error('/coverage_resume is unavailable.')
            self.core.resume_request_failed()
            return
        self.pending_resume = self.resume_client.call_async(
            Trigger.Request()
        )
        self.pending_resume.add_done_callback(
            self.resume_result_callback
        )

    def resume_result_callback(self, future) -> None:
        self.pending_resume = None
        try:
            result = future.result()
        except Exception as error:
            self.get_logger().error(f'Coverage resume failed: {error}')
            self.core.resume_request_failed()
            return
        if not result.success:
            self.get_logger().error(result.message)
            self.core.resume_request_failed()

    def _merge_static_map(self, grid: LocalGrid) -> None:
        if self.latest_map is None:
            return
        map_message = self.latest_map
        map_frame = map_message.header.frame_id or self.map_frame
        try:
            transform = self.tf_buffer.lookup_transform(
                map_frame,
                self.odom_frame,
                Time(),
                timeout=Duration(seconds=0.2),
            )
        except TransformException:
            return

        origin = map_message.info.origin.position
        origin_yaw = _yaw_from_quaternion(
            map_message.info.origin.orientation
        )
        cosine = math.cos(-origin_yaw)
        sine = math.sin(-origin_yaw)
        resolution = float(map_message.info.resolution)
        width = int(map_message.info.width)
        height = int(map_message.info.height)

        for x_cell in range(grid.width_cells):
            for y_cell in range(grid.height_cells):
                odom_point = grid.cell_to_world((x_cell, y_cell))
                map_x, map_y = _transform_point(odom_point, transform)
                dx = map_x - origin.x
                dy = map_y - origin.y
                local_x = cosine * dx - sine * dy
                local_y = sine * dx + cosine * dy
                map_cell_x = int(math.floor(local_x / resolution))
                map_cell_y = int(math.floor(local_y / resolution))
                if not (0 <= map_cell_x < width and 0 <= map_cell_y < height):
                    continue
                value = map_message.data[map_cell_y * width + map_cell_x]
                if value >= self.occupied_threshold:
                    grid.mark_occupied((x_cell, y_cell))
                elif 0 <= value <= self.free_threshold:
                    grid.mark_free((x_cell, y_cell))

    def build_grid(self, size_m: float) -> LocalGrid:
        grid = LocalGrid(
            center_x=self.odom_x_m,
            center_y=self.odom_y_m,
            size_m=size_m,
            resolution_m=self.grid_resolution_m,
        )
        self._merge_static_map(grid)
        self.observed_space.populate_grid(grid)
        for obstacle in self.obstacle_points:
            grid.mark_occupied(grid.world_to_cell(*obstacle))
        for ray in self.scan_rays:
            if ray.hit:
                mark_occlusion_shadow(
                    grid=grid,
                    origin=ray.origin,
                    endpoint=ray.endpoint,
                    shadow_length_m=self.dynamic_obstacle_shadow_m,
                )
        mark_footprint_free(
            grid,
            (self.odom_x_m, self.odom_y_m),
            self.planning_footprint,
        )
        return grid

    def try_boundary_detour(self) -> Optional[DetourPlan]:
        """Build the first detour directly from the live lidar boundary."""
        if (
            not self.boundary_detour_enabled
            or self.original_segment is None
            or not self.obstacle_points
        ):
            return None

        current = (self.odom_x_m, self.odom_y_m)
        obstacle = find_blocking_obstacle_bounds(
            obstacle_points=self.obstacle_points,
            current_point=current,
            original_segment=self.original_segment,
            footprint=self.base_footprint,
            cluster_gap_m=self.boundary_cluster_gap_m,
            corridor_margin_m=self.boundary_corridor_margin_m,
        )
        if obstacle is None:
            return None

        candidates = build_boundary_detour_candidates(
            current_point=current,
            original_segment=self.original_segment,
            obstacle=obstacle,
            footprint=self.base_footprint,
            clearance_m=self.boundary_clearance_m,
            hidden_extent_m=self.boundary_hidden_extent_m,
        )
        current_progress = self.original_segment.progress_of(current)
        for candidate in candidates:
            return_point = candidate.waypoints[-1]
            return_progress = self.original_segment.progress_of(return_point)
            if return_progress + 1e-6 < current_progress:
                continue
            if return_progress > self.original_segment.length_m + 1e-6:
                continue
            if not boundary_path_is_clear(
                candidate.waypoints,
                self.obstacle_points,
                self.base_footprint,
            ):
                continue
            self.get_logger().info(
                f'Boundary detour: current=({current[0]:.3f},{current[1]:.3f}); obstacle='
                f'x[{obstacle.x_min:.3f},{obstacle.x_max:.3f}] '
                f'y[{obstacle.y_min:.3f},{obstacle.y_max:.3f}], '
                f'side={candidate.side}, clearance='
                f'{self.boundary_clearance_m:.3f} m.'
            )
            return DetourPlan(
                success=True,
                waypoints=candidate.waypoints,
                return_point=return_point,
                window_size_m=None,
                reason='lidar_boundary',
            )

        escape_candidates = (
            build_lateral_first_escape_candidates(
                current_point=current,
                original_segment=self.original_segment,
                obstacle=obstacle,
                footprint=self.base_footprint,
                clearance_m=self.boundary_clearance_m,
                hidden_extent_m=self.boundary_hidden_extent_m,
            )
        )

        for candidate in escape_candidates:

            return_point = candidate.waypoints[-1]

            return_progress = (
                self.original_segment.progress_of(
                    return_point
                )
            )

            if (
                return_progress + 1e-6
                < current_progress
            ):
                continue

            if (
                return_progress
                > self.original_segment.length_m
                + 1e-6
            ):
                continue

            # 自救路径对其它障碍使用带5cm动态余量的footprint
            if not boundary_path_is_clear(
                candidate.waypoints,
                self.obstacle_points,
                self.base_footprint,
            ):
                continue

            self.get_logger().info(
                'Boundary lateral-first escape: '
                f'current=('
                f'{current[0]:.3f},'
                f'{current[1]:.3f}); '
                f'side={candidate.side}; '
                f'segments='
                f'{len(candidate.waypoints) - 1}.'
            )

            return DetourPlan(
                success=True,
                waypoints=candidate.waypoints,
                return_point=return_point,
                window_size_m=None,
                reason='lidar_boundary_escape',
            )

        return None

    def execute_plan(self, now_s: float) -> None:
        if (
            not self.have_odom
            or self.original_segment is None
            or not self.scan_rays
        ):
            self.get_logger().error(
                'Cannot plan: odom, original segment, or scan is missing.'
            )
            self.core.plan_finished(False, now_s)
            return

        # Never start a second A* while one request is still being processed.
        # More importantly: never wait for A* inside the 20 Hz safety timer.
        if self.astar_worker.busy:
            return

        # Fast path: lidar maximum-boundary geometry.
        boundary_plan = self.try_boundary_detour()

        if boundary_plan is not None:
            self.preferred_return_point = boundary_plan.return_point
            self.detour_path_publisher.publish(
                self.plan_to_path(boundary_plan)
            )
            self.core.plan_finished(True, now_s)

            self.get_logger().info(
                f'DETOUR_PUBLISHED sim_time={self.now_seconds():.3f}; '
                f'segments={len(boundary_plan.waypoints) - 1}; '
                f'planner={boundary_plan.reason}.'
            )
            return

        # Complex case: A* runs in its own worker.
        submitted = self.astar_worker.submit(
            plan_return_detour,
            budget_s=self.astar_time_budget_s,
            grid_builder=self.build_grid,
            start_point=(self.odom_x_m, self.odom_y_m),
            original_segment=self.original_segment,
            obstacles=tuple(self.obstacle_points),
            footprint=self.planning_footprint,
            window_sizes_m=self.local_window_sizes_m,
            return_search_step_m=self.return_search_step_m,
            return_clearance_m=self.return_clearance_m,
            preferred_return_point=self.preferred_return_point,
            unknown_is_blocked=self.unknown_is_blocked,
        )

        if submitted:
            self.get_logger().info(
                'Boundary detour unavailable; '
                'A* submitted in background with '
                f'{self.astar_time_budget_s:.2f} s budget.'
            )

    def poll_astar_plan(self, now_s: float) -> bool:
        """Consume one completed background A* request without blocking."""
        result = self.astar_worker.poll()

        if result is None:
            return False

        if result.status == 'timeout':
            self.get_logger().warning(
                f'A* reached its '
                f'{self.astar_time_budget_s:.2f} s budget; '
                'chassis stays stopped and planning will retry.'
            )
            self.core.plan_finished(False, now_s)
            return True

        if result.status == 'error':
            self.get_logger().error(
                f'Background A* failed: {result.error}'
            )
            self.core.plan_finished(False, now_s)
            return True

        plan = result.value

        if not plan.success:
            self.get_logger().warning(
                f'No A* detour path: {plan.reason}. Will retry.'
            )
            self.core.plan_finished(False, now_s)
            return True

        self.preferred_return_point = plan.return_point
        self.detour_path_publisher.publish(
            self.plan_to_path(plan)
        )
        self.core.plan_finished(True, now_s)

        self.get_logger().info(
            f'DETOUR_PUBLISHED sim_time={self.now_seconds():.3f}; '
            f'segments={len(plan.waypoints) - 1}; '
            f'planner=astar; elapsed={result.elapsed_s:.3f}s; '
            f'window={plan.window_size_m:.1f}m.'
        )
        return True

    def plan_to_path(self, plan: DetourPlan) -> Path:
        stamp = self.get_clock().now().to_msg()
        message = Path()
        message.header.stamp = stamp
        message.header.frame_id = self.odom_frame
        for index, (x_m, y_m) in enumerate(plan.waypoints):
            if index + 1 < len(plan.waypoints):
                next_x, next_y = plan.waypoints[index + 1]
                yaw = math.atan2(next_y - y_m, next_x - x_m)
            elif index > 0:
                prev_x, prev_y = plan.waypoints[index - 1]
                yaw = math.atan2(y_m - prev_y, x_m - prev_x)
            else:
                yaw = 0.0
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = float(x_m)
            pose.pose.position.y = float(y_m)
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            message.poses.append(pose)
        return message

    def grid_to_message(self, grid: LocalGrid) -> OccupancyGrid:
        """Convert a rolling grid plus footprint inflation to OccupancyGrid."""
        blocked = inflate_obstacles(grid, self.planning_footprint)
        message = OccupancyGrid()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.odom_frame
        message.info.resolution = float(grid.resolution_m)
        message.info.width = grid.width_cells
        message.info.height = grid.height_cells
        message.info.origin.position.x = grid.origin_x
        message.info.origin.position.y = grid.origin_y
        message.info.origin.orientation.w = 1.0
        data = [-1] * (grid.width_cells * grid.height_cells)
        for cell in grid.free_cells:
            data[cell[1] * grid.width_cells + cell[0]] = 0
        for cell in blocked:
            data[cell[1] * grid.width_cells + cell[0]] = 80
        for cell in grid.occupied_cells:
            data[cell[1] * grid.width_cells + cell[0]] = 100
        message.data = data
        return message

    def publish_local_grid(self) -> None:
        """Continuously publish observed local space for RViz and diagnosis."""
        if not self.have_odom or self.last_scan_time_s is None:
            return
        grid = self.build_grid(self.local_grid_display_size_m)
        self.grid_publisher.publish(self.grid_to_message(grid))

    def publish_grid_for_plan(self, plan: DetourPlan) -> None:
        if plan.window_size_m is None:
            return
        grid = self.build_grid(plan.window_size_m)
        self.grid_publisher.publish(self.grid_to_message(grid))

    def publish_footprint(self) -> None:
        message = PolygonStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.base_frame
        bounds = self.planning_footprint
        for x_m, y_m in (
            (bounds.x_min, bounds.y_min),
            (bounds.x_max, bounds.y_min),
            (bounds.x_max, bounds.y_max),
            (bounds.x_min, bounds.y_max),
        ):
            message.polygon.points.append(
                Point32(x=float(x_m), y=float(y_m), z=0.0)
            )
        self.footprint_publisher.publish(message)

    def publish_safety_corridor(self) -> None:
        """Show the current directional stop envelope in odom for RViz."""
        message = PolygonStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.odom_frame
        direction = self.last_safety_direction
        if not self.have_odom or direction is None:
            self.safety_corridor_publisher.publish(message)
            return

        travel_m = max(0.0, self.last_hazard_lookahead_m)
        bounds = swept_bounds(
            base_x=self.odom_x_m,
            base_y=self.odom_y_m,
            direction=direction,
            travel_distance_m=travel_m,
            footprint=self.planning_footprint,
        )
        for x_m, y_m in (
            (bounds.x_min, bounds.y_min),
            (bounds.x_max, bounds.y_min),
            (bounds.x_max, bounds.y_max),
            (bounds.x_min, bounds.y_max),
        ):
            message.polygon.points.append(
                Point32(x=float(x_m), y=float(y_m), z=0.0)
            )
        self.safety_corridor_publisher.publish(message)

    def publish_safety_status(
        self,
        scan_fresh: bool,
        hazard: bool,
    ) -> None:
        """Publish compact human-readable diagnostics for acceptance tests."""
        clearance = self.last_hazard_clearance_m
        clearance_text = (
            'none' if clearance is None else f'{clearance:.3f}'
        )
        direction = self.last_safety_direction or 'none'
        message = String()
        message.data = (
            f'state={self.core.state.name};'
            f'scan={"fresh" if scan_fresh else "stale"};'
            f'hazard={1 if hazard else 0};'
            f'direction={direction};'
            f'clearance_m={clearance_text};'
            f'lookahead_m={self.last_hazard_lookahead_m:.3f};'
            f'base_hits={len(self.safety_obstacle_points_base)};'
            f'odom_hits={len(self.obstacle_points)};'
            f'odom=({self.odom_x_m:.3f},{self.odom_y_m:.3f});'
            f'cmd_direction={self.last_commanded_direction or "none"};'
            f'source={self.active_source}'
        )
        self.safety_status_publisher.publish(message)

    def publish_state(self) -> None:
        message = String()
        message.data = self.core.state.name
        self.state_publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DetourManagerNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.astar_worker.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
