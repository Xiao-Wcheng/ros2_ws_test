"""Start Gazebo avoidance and serialized-map localization together."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    serialized_map = LaunchConfiguration('serialized_map')
    use_rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'serialized_map',
            description='Absolute slam_toolbox serialized map prefix.',
        ),
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('rebar_navigation'),
                    'launch',
                    'gazebo_avoidance.launch.py',
                ])
            ]),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('rebar_navigation'),
                    'launch',
                    'localization.launch.py',
                ])
            ]),
            launch_arguments={
                'serialized_map': serialized_map,
                'use_sim_time': 'true',
                'rviz': use_rviz,
            }.items(),
        ),
    ])
