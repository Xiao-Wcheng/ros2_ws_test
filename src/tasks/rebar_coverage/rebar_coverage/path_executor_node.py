"""ROS 2 node for executing a generated rebar coverage path."""

import math
from time import monotonic
from typing import Optional, Tuple

import rclpy
from robot_interfaces.msg import ChassisCommand
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from rebar_coverage.arm_interlock import joints_within_home_tolerance
from rebar_coverage.coverage_task import (
    CoverageParameters,
    rebuild_state_machine_preserving_odom,
    validate_coverage_parameters,
)
from rebar_coverage.path_executor import (
    ExecutionState,
    PathExecutionStateMachine,
    direction_to_yaw,
    waypoints_to_motion_steps,
)
from rebar_coverage.path_generator import MotionStep


class PathExecutorNode(Node):
    """Publish chassis commands and track progress using odometry."""

    def __init__(self) -> None:
        """Initialize ROS interfaces and execution state."""
        super().__init__("rebar_path_executor")

        self.declare_coverage_parameters()
        self.coverage_parameters: Optional[CoverageParameters] = None
        self.task_initialized = False
        self.latest_odom: Optional[Tuple[float, float, float, float]] = None
        self.declare_and_read_arm_interlock_parameters()

        self.command_publisher = self.create_publisher(
            ChassisCommand,
            "/chassis_command",
            10,
        )

        self.odom_subscription = self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            10,
        )
        self.joint_state_subscription = self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_state_callback,
            qos_profile_sensor_data,
        )

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.coverage_state_publisher = self.create_publisher(
            String,
            "/coverage_state",
            status_qos,
        )
        self.active_segment_publisher = self.create_publisher(
            Path,
            "/coverage_active_segment",
            status_qos,
        )
        self.original_segment_publisher = self.create_publisher(
            Path,
            "/coverage_original_segment",
            status_qos,
        )
        self.detour_subscription = self.create_subscription(
            Path,
            "/detour_path",
            self.detour_path_callback,
            10,
        )

        self.coverage_start_service = self.create_service(
            Trigger,
            "/coverage_start",
            self.coverage_start_callback,
        )

        self.coverage_stop_service = self.create_service(
            Trigger,
            "/coverage_stop",
            self.coverage_stop_callback,
        )

        self.coverage_pause_service = self.create_service(
            Trigger,
            "/coverage_pause",
            self.coverage_pause_callback,
        )

        self.coverage_resume_service = self.create_service(
            Trigger,
            "/coverage_resume",
            self.coverage_resume_callback,
        )

        self.coverage_reset_service = self.create_service(
            Trigger,
            "/coverage_reset",
            self.coverage_reset_callback,
        )

        self.sim_stop_client = self.create_client(
            Trigger,
            "/sim_stop",
        )

        self.sim_reset_client = self.create_client(
            Trigger,
            "/sim_reset",
        )

        self.machine = PathExecutionStateMachine(
            [],
            position_tolerance_m=float(
                self.get_parameter("position_tolerance_m").value
            ),
            velocity_tolerance_m_s=float(
                self.get_parameter("velocity_tolerance_m_s").value
            ),
            rebar_pitch_m=float(
                self.get_parameter("rebar_pitch_m").value
            ),
        )
        self.declare_parameter("detour_start_tolerance_m", 0.15)
        self.detour_start_tolerance_m = float(
            self.get_parameter("detour_start_tolerance_m").value
        )

        self.reset_in_progress = False
        self.pause_in_progress = False
        self.arm_interlock_stop_retry = False
        self.coverage_started = False
        self.arm_in_home = not self.require_arm_home
        self.arm_home_candidate_since_s: Optional[float] = None
        self.arm_feedback: Optional[Tuple[float, float, float]] = None
        self.last_reported_state = None
        self.original_segment_anchor: Optional[
            Tuple[float, float]
        ] = None
        self.last_active_source = "coverage"

        # 暂停过程中收到的绕障路径先保存，绝不能丢弃
        self.pending_detour_path: Optional[Path] = None

        self.command_timer = self.create_timer(
            0.1,
            self.command_timer_callback,
        )
        self.status_timer = self.create_timer(
            0.2,
            self.publish_navigation_status,
        )

        self.get_logger().info(
            "Path executor started with no automatic task loaded."
        )
        self.get_logger().info(
            "Set width_m, length_m, longitudinal_speed_m_s and "
            "lateral_speed_m_s, wait for /odom at the origin, then "
            "call /coverage_start."
        )

    def declare_coverage_parameters(self) -> None:
        """Declare task parameters without loading a hidden test task."""
        defaults = CoverageParameters()

        self.declare_parameter("width_m", defaults.width_m)
        self.declare_parameter("length_m", defaults.length_m)
        self.declare_parameter("rebar_pitch_m", defaults.rebar_pitch_m)
        self.declare_parameter(
            "lateral_step_rebars", defaults.lateral_step_rebars
        )
        self.declare_parameter(
            "longitudinal_speed_m_s", defaults.longitudinal_speed_m_s
        )
        self.declare_parameter(
            "lateral_speed_m_s", defaults.lateral_speed_m_s
        )
        self.declare_parameter(
            "start_longitudinal_direction",
            defaults.start_longitudinal_direction,
        )
        self.declare_parameter(
            "position_tolerance_m", defaults.position_tolerance_m
        )
        self.declare_parameter(
            "velocity_tolerance_m_s", defaults.velocity_tolerance_m_s
        )

    def read_coverage_parameters(self) -> CoverageParameters:
        """Read and validate already-declared live ROS parameters."""
        parameters = CoverageParameters(
            width_m=float(self.get_parameter("width_m").value),
            length_m=float(self.get_parameter("length_m").value),
            rebar_pitch_m=float(self.get_parameter("rebar_pitch_m").value),
            lateral_step_rebars=int(
                self.get_parameter("lateral_step_rebars").value
            ),
            longitudinal_speed_m_s=float(
                self.get_parameter("longitudinal_speed_m_s").value
            ),
            lateral_speed_m_s=float(
                self.get_parameter("lateral_speed_m_s").value
            ),
            start_longitudinal_direction=str(
                self.get_parameter("start_longitudinal_direction").value
            ),
            position_tolerance_m=float(
                self.get_parameter("position_tolerance_m").value
            ),
            velocity_tolerance_m_s=float(
                self.get_parameter("velocity_tolerance_m_s").value
            ),
        )

        validate_coverage_parameters(parameters)
        return parameters

    def refresh_coverage_task_from_parameters(
        self,
    ) -> Tuple[bool, str]:
        """Rebuild the READY task from live area parameters."""
        try:
            parameters = self.read_coverage_parameters()
            machine = rebuild_state_machine_preserving_odom(
                parameters,
                self.machine,
            )
            if not machine.has_odom and self.latest_odom is not None:
                machine.update_odom(
                    odom_x_m=self.latest_odom[0],
                    odom_y_m=self.latest_odom[1],
                    velocity_x_m_s=self.latest_odom[2],
                    velocity_y_m_s=self.latest_odom[3],
                )
        except ValueError as error:
            message = f"Invalid coverage parameters: {error}"
            self.get_logger().error(message)
            return False, message

        if machine.state is ExecutionState.ERROR:
            message = machine.error_message or "Coverage rebuild failed."
            self.get_logger().error(message)
            return False, message

        self.coverage_parameters = parameters
        self.machine = machine
        self.task_initialized = True
        self.log_task_parameters()
        effective_width_m = max(
            (step.target_x_m for step in machine.steps),
            default=0.0,
        )
        self.get_logger().info(
            "Coverage path generated from live area: "
            f"length_y={parameters.length_m:.3f} m, "
            f"requested_width_x={parameters.width_m:.3f} m, "
            f"effective_width_x={effective_width_m:.3f} m, "
            f"steps={len(machine.steps)}."
        )
        return True, ""

    def declare_and_read_arm_interlock_parameters(self) -> None:
        """Declare the optional chassis/arm HOME safety interlock."""
        self.require_arm_home = self.declare_parameter(
            "require_arm_home", False
        ).value
        if not self.require_arm_home:
            return

        from pathlib import Path as FilePath

        from ament_index_python.packages import get_package_share_directory
        import yaml

        share = FilePath(get_package_share_directory('robot_description'))
        config = yaml.safe_load(
            (share / 'config/arm_home.yaml').read_text(encoding='utf-8')
        )['arm_home_publisher']['ros__parameters']
        self.declare_parameter("arm_home_joint_names", config['joint_names'])
        self.declare_parameter("arm_home_positions", config['positions'])
        self.declare_parameter("arm_home_tolerance_rad", 0.03)
        self.declare_parameter("arm_home_confirm_duration_sec", 0.5)
        self.arm_home_feedback_timeout_sec = float(
            self.declare_parameter("arm_home_feedback_timeout_sec", 0.5).value
        )
        self.arm_home_joint_names = tuple(
            str(value)
            for value in self.get_parameter("arm_home_joint_names").value
        )
        self.arm_home_positions = tuple(
            float(value)
            for value in self.get_parameter("arm_home_positions").value
        )
        self.arm_home_tolerance_rad = float(
            self.get_parameter("arm_home_tolerance_rad").value
        )
        self.arm_home_confirm_duration_sec = float(
            self.get_parameter("arm_home_confirm_duration_sec").value
        )
        if len(self.arm_home_joint_names) != len(self.arm_home_positions):
            raise ValueError(
                "arm_home_joint_names and arm_home_positions must have "
                "the same length"
            )
        if (
            not self.arm_home_joint_names
            or not all(self.arm_home_joint_names)
            or len(set(self.arm_home_joint_names)) != len(self.arm_home_joint_names)
            or not all(map(math.isfinite, self.arm_home_positions))
        ):
            raise ValueError("HOME requires unique joint names and finite positions")
        for value in (self.arm_home_tolerance_rad, self.arm_home_confirm_duration_sec):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError("HOME tolerance and duration must be finite and non-negative")
        timeout = self.arm_home_feedback_timeout_sec
        if not math.isfinite(timeout) or timeout <= 0.0:
            raise ValueError("arm_home_feedback_timeout_sec must be finite and positive")

    def now_seconds(self) -> float:
        """Return ROS clock time in seconds."""
        return self.get_clock().now().nanoseconds / 1_000_000_000.0

    def _clear_arm_home(self) -> None:
        self.arm_in_home = False
        self.arm_feedback = None
        self.arm_home_candidate_since_s = None

    def _arm_home_current(self) -> bool:
        # The ROS timer freezes with Gazebo. Services and the first new
        # sample after a pause must also check the real reception gap.
        if self.arm_feedback is not None:
            ros_s, steady_s, stamp_s = self.arm_feedback
            timeout = self.arm_home_feedback_timeout_sec
            now_s = self.now_seconds()
            if not (
                0 <= now_s - ros_s < timeout
                and 0 <= monotonic() - steady_s < timeout
                and abs(now_s - stamp_s) < timeout
            ):
                self._clear_arm_home()
        return self.arm_in_home

    def joint_state_callback(self, msg: JointState) -> None:
        """Confirm HOME continuously and stop the chassis if it is lost."""
        if not self.require_arm_home:
            self.arm_in_home = True
            return

        was_home = self.arm_in_home
        self._arm_home_current()
        now_s = self.now_seconds()
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not (
            stamp_s > 0
            and abs(now_s - stamp_s) < self.arm_home_feedback_timeout_sec
            and joints_within_home_tolerance(
                msg.name, msg.position, self.arm_home_joint_names,
                self.arm_home_positions, self.arm_home_tolerance_rad,
            )
        ):
            self._clear_arm_home()
        elif self.arm_feedback is None or stamp_s > self.arm_feedback[2]:
            # Duplicates and replays never renew the reception deadline.
            self.arm_feedback = (now_s, monotonic(), stamp_s)

        if was_home and not self.arm_in_home and self.coverage_started:
            self.get_logger().error(
                "Arm left HOME or feedback expired; requesting a coverage pause."
            )
            self.request_arm_interlock_pause()
        if self.arm_feedback is None or self.arm_in_home:
            return
        if self.arm_home_candidate_since_s is None:
            self.arm_home_candidate_since_s = stamp_s
        if (
            stamp_s - self.arm_home_candidate_since_s
            >= self.arm_home_confirm_duration_sec
        ):
            self.arm_in_home = True
            self.get_logger().info(
                "Arm HOME position confirmed; chassis motion is allowed."
            )

    def request_arm_interlock_pause(self) -> None:
        """Pause progression and request the existing simulation stop."""
        if self.pause_in_progress:
            return
        if self.machine.state not in (
            ExecutionState.READY,
            ExecutionState.WAITING_FOR_TARGET,
        ):
            return

        self.machine.pause()
        self.report_state_change()
        if not self.sim_stop_client.service_is_ready():
            self.arm_interlock_stop_retry = True
            self.get_logger().error(
                "Arm interlock paused commands; waiting for /sim_stop."
            )
            return

        self.arm_interlock_stop_retry = False
        self.pause_in_progress = True
        future = self.sim_stop_client.call_async(Trigger.Request())
        future.add_done_callback(self.pause_stop_result_callback)

    def log_task_parameters(self) -> None:
        """Log the complete coverage-task configuration."""
        parameters = self.coverage_parameters
        if parameters is None:
            self.get_logger().info("Coverage task parameters are not loaded.")
            return

        self.get_logger().info(
            "Coverage parameters: "
            f"width_m={parameters.width_m:.3f}, "
            f"length_m={parameters.length_m:.3f}, "
            f"rebar_pitch_m={parameters.rebar_pitch_m:.3f}, "
            "lateral_step_rebars="
            f"{parameters.lateral_step_rebars}, "
            "longitudinal_speed_m_s="
            f"{parameters.longitudinal_speed_m_s:.3f}, "
            "lateral_speed_m_s="
            f"{parameters.lateral_speed_m_s:.3f}, "
            "start_longitudinal_direction="
            f"{parameters.start_longitudinal_direction}, "
            "position_tolerance_m="
            f"{parameters.position_tolerance_m:.4f}, "
            "velocity_tolerance_m_s="
            f"{parameters.velocity_tolerance_m_s:.4f}."
        )

    def odom_callback(self, msg: Odometry) -> None:
        """Update execution using the latest odometry."""
        if self.reset_in_progress:
            return

        self.latest_odom = (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            float(msg.twist.twist.linear.x),
            float(msg.twist.twist.linear.y),
        )

        if not self.task_initialized:
            return

        self.machine.update_odom(
            odom_x_m=self.latest_odom[0],
            odom_y_m=self.latest_odom[1],
            velocity_x_m_s=self.latest_odom[2],
            velocity_y_m_s=self.latest_odom[3],
        )

        self.report_state_change()

    def command_timer_callback(self) -> None:
        """Publish at most one command during each timer cycle."""
        if self.reset_in_progress:
            return

        if not self.coverage_started:
            return

        if self.arm_interlock_stop_retry:
            if self.sim_stop_client.service_is_ready():
                self.arm_interlock_stop_retry = False
                self.pause_in_progress = True
                future = self.sim_stop_client.call_async(Trigger.Request())
                future.add_done_callback(self.pause_stop_result_callback)
            return

        if self.require_arm_home and not self._arm_home_current():
            self.request_arm_interlock_pause()
            return

        command = self.machine.next_command()

        if command is None:
            self.report_state_change()
            return

        cmd, value = command

        message = ChassisCommand()
        message.cmd = int(cmd)
        message.value = float(value)

        self.command_publisher.publish(message)

        self.get_logger().info(
            f"Published /chassis_command: cmd={cmd}, "
            f"value={value:.3f}"
        )

        self.report_state_change()

    def _pose_stamped(
        self,
        x_m: float,
        y_m: float,
        stamp,
        yaw_rad: float = 0.0,
    ) -> PoseStamped:
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = "odom"
        pose.pose.position.x = float(x_m)
        pose.pose.position.y = float(y_m)
        pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
        return pose

    def _segment_path(
        self,
        start: Tuple[float, float],
        step: Optional[MotionStep],
        stamp,
    ) -> Path:
        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = "odom"
        if step is None:
            return path
        route_yaw = direction_to_yaw(step.direction)
        path.poses = [
            self._pose_stamped(
                start[0], start[1], stamp, route_yaw
            ),
            self._pose_stamped(
                step.target_x_m,
                step.target_y_m,
                stamp,
                route_yaw,
            ),
        ]
        return path

    def publish_navigation_status(self) -> None:
        """Publish standard status and segment topics for avoidance."""
        stamp = self.get_clock().now().to_msg()
        current = (self.machine.odom_x_m, self.machine.odom_y_m)
        source = self.machine.active_source

        state_message = String()
        state_message.data = f"{self.machine.state.name}:{source}"
        self.coverage_state_publisher.publish(state_message)

        self.active_segment_publisher.publish(
            self._segment_path(
                current,
                self.machine.active_step,
                stamp,
            )
        )

        original_start = (
            self.original_segment_anchor
            if self.original_segment_anchor is not None
            else current
        )
        self.original_segment_publisher.publish(
            self._segment_path(
                original_start,
                self.machine.original_step,
                stamp,
            )
        )

        if self.last_active_source == "detour" and source == "coverage":
            self.original_segment_anchor = None
        self.last_active_source = source

    def detour_path_callback(self, msg: Path) -> None:
        """接收安全停车后的正交绕障路线."""
        if not self.coverage_started or self.coverage_parameters is None:
            self.get_logger().warning(
                'Ignored /detour_path because '
                'coverage is not running.'
            )
            return

        if self.require_arm_home and (
            self.arm_interlock_stop_retry or not self._arm_home_current()
        ):
            self.get_logger().warning("Ignored detour while HOME interlock is active.")
            return

        # /sim_stop 还在异步收尾时，先保存路径
        if self.pause_in_progress:
            self.pending_detour_path = msg
            self.get_logger().warning(
                'Queued /detour_path until '
                '/sim_stop finishes.'
            )
            return

        # 防止 PAUSED 状态消息和 detour_path
        # 到达顺序存在几毫秒竞争
        if self.machine.state is not ExecutionState.PAUSED:

            stopped = (
                abs(self.machine.velocity_x_m_s)
                <= self.coverage_parameters.velocity_tolerance_m_s
                and
                abs(self.machine.velocity_y_m_s)
                <= self.coverage_parameters.velocity_tolerance_m_s
            )

            if (
                stopped
                and self.machine.state in (
                    ExecutionState.READY,
                    ExecutionState.WAITING_FOR_TARGET,
                )
            ):
                self.machine.pause()
                self.report_state_change()

            else:
                self.get_logger().warning(
                    'Ignored /detour_path because '
                    'coverage is not paused.'
                )
                return

        if msg.header.frame_id not in ('', 'odom'):
            self.get_logger().error(
                '/detour_path must use the odom frame.'
            )
            return

        waypoints = [
            (
                float(pose.pose.position.x),
                float(pose.pose.position.y),
            )
            for pose in msg.poses
        ]

        if len(waypoints) < 2:
            self.get_logger().error(
                '/detour_path needs at least two poses.'
            )
            return

        current = (
            self.machine.odom_x_m,
            self.machine.odom_y_m,
        )

        start_error = (
            (waypoints[0][0] - current[0]) ** 2
            + (waypoints[0][1] - current[1]) ** 2
        ) ** 0.5

        if start_error > self.detour_start_tolerance_m:
            self.get_logger().error(
                '/detour_path start is too far '
                'from current odom: '
                f'error={start_error:.3f} m.'
            )
            return

        # 强制以机器人此刻真实位置开始绕障
        waypoints[0] = current

        try:
            steps = waypoints_to_motion_steps(
                waypoints=waypoints,
                longitudinal_speed_m_s=(
                    self.coverage_parameters
                    .longitudinal_speed_m_s
                ),
                lateral_speed_m_s=(
                    self.coverage_parameters
                    .lateral_speed_m_s
                ),
                rebar_pitch_m=(
                    self.coverage_parameters
                    .rebar_pitch_m
                ),
            )

        except ValueError as error:
            self.get_logger().error(
                f'Rejected /detour_path: {error}'
            )
            return

        if self.original_segment_anchor is None:
            self.original_segment_anchor = current

        if not self.machine.inject_detour(steps):
            self.get_logger().error(
                'Coverage state rejected '
                'the detour queue.'
            )
            return

        self.pending_detour_path = None
        self.last_reported_state = None

        self.get_logger().info(
            f'Accepted {len(steps)} '
            'orthogonal detour steps.'
        )

        self.report_state_change()
        self.publish_navigation_status()

    def coverage_start_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        """Start command publication after odometry is ready."""
        if self.reset_in_progress:
            response.success = False
            response.message = "Coverage reset is in progress."
            return response

        if self.pause_in_progress:
            response.success = False
            response.message = "Coverage pause is in progress."
            return response

        if self.coverage_started:
            response.success = False
            response.message = "Coverage task is already running."
            return response

        if self.require_arm_home and not self._arm_home_current():
            response.success = False
            response.message = (
                "Cannot start coverage: arm is not confirmed at HOME."
            )
            return response

        if self.task_initialized:
            if self.machine.state is ExecutionState.STOPPED:
                response.success = False
                response.message = (
                    "Coverage task is stopped; reset it first."
                )
                return response

            if self.machine.state is ExecutionState.PAUSED:
                response.success = False
                response.message = (
                    "Coverage task is paused; use /coverage_resume."
                )
                return response

            if self.machine.state is ExecutionState.COMPLETED:
                response.success = False
                response.message = (
                    "Coverage task is complete; reset it first."
                )
                return response

            if self.machine.state is ExecutionState.ERROR:
                response.success = False
                response.message = (
                    self.machine.error_message
                    or "Coverage task is in an error state."
                )
                return response

        refreshed, message = self.refresh_coverage_task_from_parameters()
        if not refreshed:
            response.success = False
            response.message = message
            return response

        if not self.machine.has_odom:
            response.success = False
            response.message = "Waiting for /odom at the origin."
            return response

        if self.machine.state is not ExecutionState.READY:
            response.success = False
            response.message = "Coverage task is not ready to start."
            return response

        self.coverage_started = True
        self.last_reported_state = None
        self.report_state_change()

        response.success = True
        response.message = "Coverage task started."
        return response

    def coverage_pause_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        """Pause the task and stop the current Gazebo motion."""
        if not self.coverage_started:
            response.success = False
            response.message = (
                "Coverage task has not been started."
            )
            return response

        if self.pause_in_progress:
            response.success = False
            response.message = "Coverage pause is already in progress."
            return response

        if self.machine.state not in (
            ExecutionState.READY,
            ExecutionState.WAITING_FOR_TARGET,
        ):
            response.success = False
            response.message = (
                "Coverage task is not currently running."
            )
            return response

        if not self.sim_stop_client.service_is_ready():
            response.success = False
            response.message = "/sim_stop is unavailable."
            return response

        self.machine.pause()
        self.pause_in_progress = True
        self.report_state_change()

        future = self.sim_stop_client.call_async(
            Trigger.Request()
        )
        future.add_done_callback(
            self.pause_stop_result_callback
        )

        response.success = True
        response.message = "Coverage pause requested."
        return response

    def pause_stop_result_callback(self, future) -> None:
        """暂停完成后立即处理等待中的绕障路线."""
        self.pause_in_progress = False

        try:
            result = future.result()

        except Exception as error:
            self.machine.fail(
                f'/sim_stop during pause failed: {error}'
            )
            self.report_state_change()
            return

        if not result.success:
            self.machine.fail(result.message)
            self.report_state_change()
            return

        self.get_logger().info(
            'Coverage paused and simulation '
            'motion stopped.'
        )

        # 如果 detour_path 比 /sim_stop 完成得早，
        # 现在立刻执行，不能丢掉
        if self.pending_detour_path is not None:

            pending = self.pending_detour_path
            self.pending_detour_path = None

            self.get_logger().info(
                'Processing queued /detour_path '
                'after stop confirmation.'
            )

            self.detour_path_callback(pending)

    def coverage_resume_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        """Resume the unfinished part of the paused step."""
        if self.pause_in_progress or self.arm_interlock_stop_retry:
            response.success = False
            response.message = (
                "Wait for the simulation to finish stopping."
            )
            return response

        if self.require_arm_home and not self._arm_home_current():
            response.success = False
            response.message = (
                "Cannot resume coverage: arm is not confirmed at HOME."
            )
            return response

        if self.machine.state is not ExecutionState.PAUSED:
            response.success = False
            response.message = "Coverage task is not paused."
            return response

        if not self.machine.resume():
            response.success = False
            response.message = (
                self.machine.error_message
                or "Coverage resume failed."
            )
            self.report_state_change()
            return response

        self.last_reported_state = None
        self.report_state_change()

        response.success = True
        response.message = "Coverage resumed."
        return response

    def coverage_stop_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        """Stop current motion and cancel task progression."""
        self.coverage_started = False
        self.arm_interlock_stop_retry = False
        self.machine.stop()
        self.original_segment_anchor = None
        self.report_state_change()

        if not self.sim_stop_client.service_is_ready():
            response.success = False
            response.message = (
                "Coverage task stopped, but /sim_stop is unavailable."
            )
            self.get_logger().error(response.message)
            return response

        future = self.sim_stop_client.call_async(Trigger.Request())
        future.add_done_callback(self.sim_stop_result_callback)

        response.success = True
        response.message = "Coverage stop requested."
        return response

    def sim_stop_result_callback(self, future) -> None:
        """Log the result of an asynchronous simulation stop."""
        try:
            result = future.result()
        except Exception as error:
            self.get_logger().error(
                f"/sim_stop call failed: {error}"
            )
            return

        if result.success:
            self.get_logger().info(result.message)
        else:
            self.get_logger().warning(result.message)

    def coverage_reset_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        """Stop, reset Gazebo, and restart task progress from zero."""
        if self.reset_in_progress:
            response.success = False
            response.message = "Coverage reset is already in progress."
            return response

        if self.pause_in_progress:
            response.success = False
            response.message = (
                "Wait for the coverage pause to finish."
            )
            return response

        if not self.sim_stop_client.service_is_ready():
            response.success = False
            response.message = "/sim_stop is unavailable."
            return response

        if not self.sim_reset_client.service_is_ready():
            response.success = False
            response.message = "/sim_reset is unavailable."
            return response

        self.coverage_started = False
        self.arm_interlock_stop_retry = False
        self.machine.stop()
        self.reset_in_progress = True
        self.report_state_change()

        future = self.sim_stop_client.call_async(Trigger.Request())
        future.add_done_callback(self.stop_before_reset_callback)

        response.success = True
        response.message = "Coverage reset requested."
        return response

    def stop_before_reset_callback(self, future) -> None:
        """Call simulation reset after the stop request returns."""
        try:
            result = future.result()

            if not result.success:
                self.get_logger().warning(result.message)
        except Exception as error:
            self.get_logger().warning(
                f"/sim_stop before reset failed: {error}"
            )

        reset_future = self.sim_reset_client.call_async(
            Trigger.Request()
        )
        reset_future.add_done_callback(self.sim_reset_result_callback)

    def sim_reset_result_callback(self, future) -> None:
        """Clear task progress after Gazebo reset completes."""
        try:
            result = future.result()
        except Exception as error:
            self.reset_in_progress = False
            self.machine.fail(
                f"/sim_reset call failed: {error}"
            )
            self.report_state_change()
            return

        self.reset_in_progress = False

        if not result.success:
            self.machine.fail(result.message)
            self.report_state_change()
            return

        self.machine.reset()
        self.latest_odom = None
        self.coverage_started = False
        self.original_segment_anchor = None
        self.last_reported_state = None

        self.get_logger().info(result.message)
        self.get_logger().info(
            "Coverage progress cleared; waiting for odom origin."
        )

        self.report_state_change()

    def report_state_change(self) -> None:
        """Log state changes without repeating identical messages."""
        if self.machine.state is self.last_reported_state:
            return

        self.last_reported_state = self.machine.state

        if self.machine.state is ExecutionState.WAITING_FOR_ODOM:
            self.get_logger().info(
                "Waiting for /odom at the origin."
            )

        elif self.machine.state is ExecutionState.READY:
            if not self.coverage_started:
                self.get_logger().info(
                    "Coverage is ready; waiting for "
                    "/coverage_start."
                )
            else:
                if self.machine.active_source == "detour":
                    self.get_logger().info(
                        "Preparing detour step "
                        f"{self.machine.detour_step_index + 1}/"
                        f"{len(self.machine.detour_steps)}."
                    )
                else:
                    self.get_logger().info(
                        "Preparing coverage step "
                        f"{self.machine.step_index + 1}/"
                        f"{len(self.machine.steps)}."
                    )

        elif self.machine.state is ExecutionState.WAITING_FOR_TARGET:
            step = self.machine.active_step
            if step is not None:
                self.get_logger().info(
                    "Waiting for "
                    f"{self.machine.active_source} target: "
                    f"x={step.target_x_m:.3f}, "
                    f"y={step.target_y_m:.3f}."
                )

        elif self.machine.state is ExecutionState.PAUSED:
            self.get_logger().info(
                "Coverage task paused."
            )

        elif self.machine.state is ExecutionState.STOPPED:
            self.get_logger().info(
                "Coverage task stopped."
            )

        elif self.machine.state is ExecutionState.COMPLETED:
            self.get_logger().info(
                "Coverage path completed."
            )

        elif self.machine.state is ExecutionState.ERROR:
            self.get_logger().error(
                self.machine.error_message
            )

    def stop_simulation_before_shutdown(self) -> None:
        """Attempt to stop Gazebo motion before destroying the node."""
        self.machine.stop()

        if not self.sim_stop_client.wait_for_service(
            timeout_sec=0.5,
        ):
            self.get_logger().warning(
                "Cannot stop simulation during shutdown: "
                "/sim_stop unavailable."
            )
            return

        future = self.sim_stop_client.call_async(
            Trigger.Request()
        )

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=2.0,
        )

        if not future.done():
            self.get_logger().warning(
                "Timed out waiting for /sim_stop during shutdown."
            )
            return

        try:
            result = future.result()
        except Exception as error:
            self.get_logger().warning(
                f"Shutdown /sim_stop failed: {error}"
            )
            return

        if result.success:
            self.get_logger().info(
                "Simulation motion stopped before shutdown."
            )
        else:
            self.get_logger().warning(result.message)


def main(args=None) -> None:
    """Run the ROS 2 path executor node."""
    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO,
    )
    node = PathExecutorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info(
            "Keyboard interrupt received."
        )
    finally:
        if rclpy.ok():
            node.stop_simulation_before_shutdown()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
