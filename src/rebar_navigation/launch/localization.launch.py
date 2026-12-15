"""Launch slam_toolbox localization from a serialized pose graph."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory('rebar_navigation'))
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('rviz')
    serialized_map = LaunchConfiguration('serialized_map')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'serialized_map',
            description=(
                'Absolute path prefix of a slam_toolbox serialized '
                'pose graph (.posegraph/.data pair).'
            ),
        ),
        Node(
            package='slam_toolbox',
            executable='localization_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                str(share / 'config' / 'slam_localization.yaml'),
                {
                    'use_sim_time': use_sim_time,
                    'map_file_name': serialized_map,
                },
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rebar_navigation_rviz',
            output='screen',
            condition=IfCondition(use_rviz),
            arguments=['-d', str(share / 'rviz' / 'rebar_navigation.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
