"""Launch the rebar coverage path executor."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Create the coverage executor launch description."""
    package_share = get_package_share_directory('rebar_coverage')
    parameters_file = os.path.join(
        package_share,
        'config',
        'coverage_runtime.yaml',
    )
    use_sim_time = LaunchConfiguration('use_sim_time')
    config_file = LaunchConfiguration('config_file')
    require_arm_home = LaunchConfiguration('require_arm_home')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
        ),
        DeclareLaunchArgument(
            'config_file',
            default_value=parameters_file,
            description='Coverage YAML. Runtime default requires explicit area/speeds.',
        ),
        DeclareLaunchArgument(
            'require_arm_home',
            default_value='false',
            description='Block chassis motion until the arm is at HOME.',
        ),
        Node(
            package='rebar_coverage',
            executable='execute_path',
            name='rebar_path_executor',
            output='screen',
            parameters=[
                config_file,
                {
                    'use_sim_time': use_sim_time,
                    'require_arm_home': require_arm_home,
                },
            ],
        ),
    ])
