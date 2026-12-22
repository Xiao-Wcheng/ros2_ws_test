"""Start Gazebo avoidance and slam_toolbox mapping together."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_arm_control = LaunchConfiguration('use_arm_control')
    start_arm_home = LaunchConfiguration('start_arm_home')
    use_rviz = LaunchConfiguration('rviz')
    coverage_config = LaunchConfiguration('coverage_config')

    return LaunchDescription([
        DeclareLaunchArgument('use_arm_control', default_value='true'),
        DeclareLaunchArgument('start_arm_home', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_render', default_value='auto',
                              choices=['auto', 'software', 'system']),
        DeclareLaunchArgument(
            'coverage_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('rebar_coverage'),
                'config',
                'coverage_test.yaml',
            ]),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('robot_bringup'),
                    'launch',
                    'gazebo_avoidance.launch.py',
                ])
            ]),
            launch_arguments={
                'use_arm_control': use_arm_control,
                'start_arm_home': start_arm_home,
                'coverage_config': coverage_config,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('robot_navigation'),
                    'launch',
                    'mapping.launch.py',
                ])
            ]),
            launch_arguments={
                'use_sim_time': 'true',
                'rviz': use_rviz,
                'rviz_render': LaunchConfiguration('rviz_render'),
            }.items(),
        ),
    ])
