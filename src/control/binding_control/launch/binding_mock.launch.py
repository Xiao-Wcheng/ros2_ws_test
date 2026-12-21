"""In-memory binding test. Never starts the real PLC bridge."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('trigger_only', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('outcome', default_value='success',
                              choices=['success', 'fault', 'disconnect', 'interlock', 'timeout']),
        Node(package='binding_control', executable='binding_mock', output='screen',
             parameters=[{'outcome': LaunchConfiguration('outcome'),
                          'trigger_only': LaunchConfiguration('trigger_only')}]),
    ])
