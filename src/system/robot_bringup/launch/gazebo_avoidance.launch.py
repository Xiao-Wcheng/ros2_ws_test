"""Start the existing Gazebo robot, coverage task, and local avoidance."""

import math
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def prepare_simulation(context):
    options = context.launch_configurations
    if options['use_arm_control'].strip().lower() not in ('true', '1'):
        raise ValueError('Coverage requires HOME feedback. Enable use_arm_control or run gazebo_sensor_motion.launch.py for chassis only.')
    config = yaml.safe_load(Path(options['coverage_config']).expanduser().read_text(encoding='utf-8'))
    pitch = float(config['rebar_path_executor']['ros__parameters'].get('rebar_pitch_m', 0.15))
    if not math.isfinite(pitch) or pitch <= 0:
        raise ValueError('rebar_pitch_m must be finite and positive')
    options['rebar_pitch_m'] = str(pitch)


def generate_launch_description() -> LaunchDescription:
    use_arm_control = LaunchConfiguration('use_arm_control')
    start_arm_home = LaunchConfiguration('start_arm_home')
    coverage_config = LaunchConfiguration('coverage_config')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('robot_bringup'),
                'launch',
                'gazebo_sensor_motion.launch.py',
            ])
        ]),
        launch_arguments={
            'use_arm_control': use_arm_control,
            'start_arm_home': start_arm_home,
            'rebar_pitch_m': LaunchConfiguration('rebar_pitch_m'),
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
                    FindPackageShare('robot_navigation'),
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
        OpaqueFunction(function=prepare_simulation),
        simulation,
        coverage,
        avoidance,
    ])
