#!/usr/bin/env python3
"""Publish one validated HOME trajectory after the arm controller is ready."""

import rclpy
from builtin_interfaces.msg import Duration as DurationMsg
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_home_core import validate_home_configuration


class ArmHomePublisher(Node):
    """Wait for the trajectory controller and command the configured HOME pose."""

    def __init__(self) -> None:
        super().__init__("arm_home_publisher")

        default_names = [f"J-RB{index}" for index in range(1, 6)]
        self.declare_parameter("joint_names", default_names)
        self.declare_parameter("positions", [0.0] * len(default_names))
        self.declare_parameter("move_duration_sec", 3.0)
        self.declare_parameter("publish_retries", 1)
        self.declare_parameter("controller_wait_timeout_sec", 30.0)

        duration = self.get_parameter("move_duration_sec").value
        retries = self.get_parameter("publish_retries").value
        self._joint_names, self._positions = validate_home_configuration(
            self.get_parameter("joint_names").value,
            self.get_parameter("positions").value,
            duration,
            retries,
        )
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
