#!/usr/bin/env python3
"""Publish a simulated HOME trajectory after the Gazebo arm controller is ready."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration as DurationMsg
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

from arm_home_core import validate_home_configuration


class ArmHomePublisher(Node):
    """Wait for the trajectory controller and command the configured HOME pose."""

    def __init__(self) -> None:
        super().__init__("arm_home_publisher")

        if not self.get_parameter("use_sim_time").value:
            raise ValueError("The Gazebo HOME publisher requires use_sim_time=true")

        config = Path(get_package_share_directory("robot_description")) / "config/arm_home.yaml"
        defaults = yaml.safe_load(config.read_text(encoding="utf-8"))[
            "arm_home_publisher"]["ros__parameters"]
        for key in ("joint_names", "positions", "move_duration_sec",
                    "publish_retries", "controller_wait_timeout_sec"):
            self.declare_parameter(key, defaults[key])

        duration = self.get_parameter("move_duration_sec").value
        retries = self.get_parameter("publish_retries").value
        self._joint_names, self._positions = validate_home_configuration(
            self.get_parameter("joint_names").value,
            self.get_parameter("positions").value,
            duration,
            retries,
        )
        if set(self._joint_names) != set(defaults["joint_names"]):
            raise ValueError("joint_names must match the simulated arm controller")
        self._duration_sec = float(duration)
        self._remaining_publishes = int(retries)
        self._wait_timeout_sec = float(
            self.get_parameter("controller_wait_timeout_sec").value
        )
        if self._wait_timeout_sec <= 0.0:
            raise ValueError("controller_wait_timeout_sec must be positive")

        self._publisher = self.create_publisher(
            JointTrajectory,
            "/arm_controller/joint_trajectory",
            10,
        )
        self._elapsed_sec = 0.0
        self._shutdown_delay_ticks = None
        self._timer_period_sec = 0.25
        self._timer = self.create_timer(self._timer_period_sec, self._on_timer)
        self.get_logger().info("Waiting for /arm_controller/joint_trajectory")

    def _build_message(self) -> JointTrajectory:
        message = JointTrajectory()
        message.header.stamp = self.get_clock().now().to_msg()
        message.joint_names = self._joint_names

        point = JointTrajectoryPoint()
        point.positions = self._positions
        whole_seconds = int(self._duration_sec)
        nanoseconds = int(round((self._duration_sec - whole_seconds) * 1e9))
        point.time_from_start = DurationMsg(
            sec=whole_seconds,
            nanosec=nanoseconds,
        )
        message.points = [point]
        return message

    def _on_timer(self) -> None:
        if self._shutdown_delay_ticks is not None:
            self._shutdown_delay_ticks -= 1
            if self._shutdown_delay_ticks <= 0 and rclpy.ok():
                rclpy.shutdown()
            return

        self._elapsed_sec += self._timer_period_sec
        if self._publisher.get_subscription_count() == 0:
            if self._elapsed_sec >= self._wait_timeout_sec:
                self.get_logger().error(
                    "Arm controller did not subscribe before timeout"
                )
                if rclpy.ok():
                    rclpy.shutdown()
            return

        self._publisher.publish(self._build_message())
        self._remaining_publishes -= 1
        self.get_logger().info(
            "Published HOME trajectory for: " + ", ".join(self._joint_names)
        )
        if self._remaining_publishes <= 0:
            # Keep the process alive briefly so DDS can flush the message.
            self._shutdown_delay_ticks = 4


def main(args=None) -> None:
    """Run the one-shot HOME publisher."""
    rclpy.init(args=args)
    node = None
    try:
        node = ArmHomePublisher()
        rclpy.spin(node)
    except (TypeError, ValueError) as error:
        if node is not None:
            node.get_logger().error(str(error))
        else:
            print(f"Invalid arm HOME configuration: {error}")
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
