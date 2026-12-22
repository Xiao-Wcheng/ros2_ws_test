#!/usr/bin/env python3
"""Mask lidar returns caused by the arm in its fixed HOME travel pose."""

from copy import copy

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from lidar_self_filter_core import mask_self_returns


class LidarSelfFilter(Node):
    """Convert /scan_raw into the navigation-facing /scan topic."""

    def __init__(self) -> None:
        super().__init__('lidar_self_filter')

        self.declare_parameter('input_topic', '/scan_raw')
        self.declare_parameter('output_topic', '/scan')
        self.declare_parameter('blocked_angle_min_rad', -1.80)
        self.declare_parameter('blocked_angle_max_rad', -1.20)
        self.declare_parameter('self_range_max_m', 0.90)
        self.declare_parameter('filter_with_body_bounds', False)
        self.declare_parameter('body_bounds', [-0.3379, 0.7447, -0.3325, 0.3325])
        self.declare_parameter('laser_x_m', 0.0)
        self.declare_parameter('laser_y_m', 0.0)
        self.declare_parameter('laser_yaw_rad', 0.0)
        self.body_options = dict(
            body_bounds=(self.get_parameter('body_bounds').value
                         if self.get_parameter('filter_with_body_bounds').value else None),
            laser_x_m=float(self.get_parameter('laser_x_m').value),
            laser_y_m=float(self.get_parameter('laser_y_m').value),
            laser_yaw_rad=float(self.get_parameter('laser_yaw_rad').value),
        )

        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        self.blocked_angle_min = float(
            self.get_parameter('blocked_angle_min_rad').value
        )
        self.blocked_angle_max = float(
            self.get_parameter('blocked_angle_max_rad').value
        )
        self.self_range_max = float(
            self.get_parameter('self_range_max_m').value
        )

        if self.blocked_angle_min >= self.blocked_angle_max:
            raise ValueError(
                'blocked_angle_min_rad must be less than '
                'blocked_angle_max_rad'
            )
        if self.self_range_max <= 0.0:
            raise ValueError('self_range_max_m must be greater than zero')
        mask_self_returns([], 0.0, 1.0, self.blocked_angle_min,
                          self.blocked_angle_max, self.self_range_max, **self.body_options)

        self.publisher = self.create_publisher(
            LaserScan,
            output_topic,
            qos_profile_sensor_data,
        )
        self.subscription = self.create_subscription(
            LaserScan,
            input_topic,
            self.scan_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            'Lidar self filter: '
            f'{input_topic} -> {output_topic}, '
            f'arm_sector=[{self.blocked_angle_min:.3f}, '
            f'{self.blocked_angle_max:.3f}] rad, '
            f'self_range_max={self.self_range_max:.3f} m.'
        )

    def scan_callback(self, message: LaserScan) -> None:
        """Mask HOME-pose arm returns and preserve message metadata."""
        # Only ranges are replaced. Never mutate the shared header or intensities.
        filtered = copy(message)
        filtered.ranges = mask_self_returns(
            ranges=message.ranges,
            angle_min=float(message.angle_min),
            angle_increment=float(message.angle_increment),
            blocked_angle_min=self.blocked_angle_min,
            blocked_angle_max=self.blocked_angle_max,
            self_range_max=self.self_range_max,
            **self.body_options,
        )
        self.publisher.publish(filtered)


def main(args=None) -> None:
    """Run the lidar self-filter node."""
    rclpy.init(args=args)
    node = LidarSelfFilter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
