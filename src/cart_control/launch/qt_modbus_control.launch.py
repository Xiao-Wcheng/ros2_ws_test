"""Compatibility launch name for the current S7/Snap7 cart control.

Despite the historical filename, this starts the S7 bridge and keyboard node.
No motion setpoint is written automatically at startup.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('plc_ip', default_value='192.168.1.1'),
        DeclareLaunchArgument('plc_rack', default_value='0'),
        DeclareLaunchArgument('plc_slot', default_value='1'),
        Node(
            package='cart_control',
            executable='s7_plc_bridge',
            name='s7_plc_bridge',
            parameters=[{
                'plc_ip': LaunchConfiguration('plc_ip'),
                'plc_rack': ParameterValue(
                    LaunchConfiguration('plc_rack'), value_type=int
                ),
                'plc_slot': ParameterValue(
                    LaunchConfiguration('plc_slot'), value_type=int
                ),
            }],
            output='screen',
            emulate_tty=True,
        ),
        Node(
            package='cart_control',
            executable='keyboard_control',
            name='keyboard_control',
            output='screen',
            emulate_tty=True,
        ),
    ])
