"""Launch only the rebar-specific obstacle and detour manager."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    package_share = Path(
        get_package_share_directory('rebar_navigation')
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use Gazebo clock for avoidance timers.',
        ),
        Node(
            package='rebar_navigation',
            executable='detour_manager',
            name='detour_manager',
            output='screen',
            parameters=[
                str(package_share / 'config' / 'rebar_navigation.yaml'),
                {'use_sim_time': use_sim_time},
            ],
        ),
    ])
