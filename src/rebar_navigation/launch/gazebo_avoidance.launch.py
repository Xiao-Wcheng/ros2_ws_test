"""Start the existing Gazebo robot, coverage task, and local avoidance."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_arm_control = LaunchConfiguration('use_arm_control')
    start_arm_home = LaunchConfiguration('start_arm_home')
    coverage_config = LaunchConfiguration('coverage_config')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('bringup'),
                'launch',
                'gazebo_sensor_motion.launch.py',
            ])
        ]),
        launch_arguments={
            'use_arm_control': use_arm_control,
            'start_arm_home': start_arm_home,
        }.items(),
    )

    coverage = TimerAction(
        period=6.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('rebar_coverage'),
                    'launch',
                    'coverage.launch.py',
                ])
            ]),
            launch_arguments={
                'use_sim_time': 'true',
                'require_arm_home': 'true',
                'config_file': coverage_config,
            }.items(),
        )],
    )

    avoidance = TimerAction(
        period=6.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('rebar_navigation'),
                    'launch',
                    'avoidance.launch.py',
                ])
            ]),
            launch_arguments={'use_sim_time': 'true'}.items(),
        )],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_arm_control',
            default_value='true',
        ),
        DeclareLaunchArgument(
            'start_arm_home',
            default_value='true',
        ),
        DeclareLaunchArgument(
            'coverage_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('rebar_coverage'),
                'config',
                'coverage_test.yaml',
            ]),
            description='Coverage route YAML for this avoidance run.',
        ),
        simulation,
        coverage,
        avoidance,
    ])
