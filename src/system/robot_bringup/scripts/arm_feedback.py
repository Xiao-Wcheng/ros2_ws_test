#!/usr/bin/env python3
"""Show fresh controller measurements in RViz without sending commands."""

from time import monotonic_ns

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from arm_feedback_core import ARM_NAMES, CHASSIS_NAMES, Feedback


DISPLAY = '/display_joint_states'
JOINTS = '/arm/joint_states'
STATUS = '/arm/status'


class ArmDisplay(Node):
    """Only arm messages carry measured angles. The chassis stays at display zero."""

    def __init__(self):
        super().__init__('arm_display')
        if self.get_parameter('use_sim_time').value:
            raise ValueError('Hardware feedback requires a real clock')
        self.feedback = Feedback(self.declare_parameter('robot_description', '').value)
        self.output = self.create_publisher(JointState, DISPLAY, 5)
        self.health = self.create_publisher(String, '/arm_display/status', 1)
        self.previous = None
        self.create_subscription(String, STATUS, self.on_status, 1)
        self.create_subscription(JointState, JOINTS, self.on_sample, 1)
        self.create_timer(0.1, self.report)

    def source(self):
        # A fresh mode string must belong to the same pair of publishers as
        # the joint samples. Wait after discovery changes or driver restarts.
        pair = []
        for topic in (STATUS, JOINTS):
            endpoints = self.get_publishers_info_by_topic(topic)
            if len(endpoints) != 1:
                return None
            endpoint = endpoints[0]
            if endpoint.node_name != 'arm' or endpoint.node_namespace != '/':
                return None
            pair.append(bytes(endpoint.endpoint_gid))
        return tuple(pair)

    def on_status(self, msg):
        self.feedback.status(msg.data, self.source(), monotonic_ns())

    def on_sample(self, msg):
        if self.count_publishers(DISPLAY) != 1:
            self.feedback.invalidate('display_publisher_conflict')
            return
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if not 0 <= stamp.nanosec < 1_000_000_000:
            stamp_ns = 0
        positions = self.feedback.update(
            msg.name, msg.position, stamp_ns, self.get_clock().now().nanoseconds,
            monotonic_ns(), self.source())
        if positions is not None:
            state = JointState(name=list(ARM_NAMES), position=positions)
            state.header.stamp = stamp
            self.output.publish(state)

    def report(self):
        now = self.get_clock().now()
        if self.count_publishers(DISPLAY) == 1:
            state = JointState(name=list(CHASSIS_NAMES), position=[0.0] * len(CHASSIS_NAMES))
            state.header.stamp = now.to_msg()
            self.output.publish(state)
        else:
            self.feedback.invalidate('display_publisher_conflict')
        reason = self.feedback.summary(now.nanoseconds, monotonic_ns(), self.source())
        age = (now.nanoseconds - self.feedback.last_stamp) // 1_000_000
        self.health.publish(String(data=(
            f'state={reason} sample_age_ms={age if self.feedback.last_stamp else -1} '
            'chassis=display_zero')))
        if self.previous != reason:
            log = self.get_logger()
            if reason == 'live':
                log.info('Displaying measured RML63 joint angles in radians')
            else:
                log.warning(f'Arm display paused ({reason}). RViz may retain the last pose.')
            self.previous = reason


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArmDisplay()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
