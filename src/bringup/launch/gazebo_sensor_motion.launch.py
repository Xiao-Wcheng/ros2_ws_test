from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_arm_control = LaunchConfiguration('use_arm_control')
    use_robot_collision = LaunchConfiguration('use_robot_collision')
    start_arm_home = LaunchConfiguration('start_arm_home')
    binding_tip_xyz = LaunchConfiguration('binding_tip_xyz')

    gazebo_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gazebo'),
                'launch',
                'gazebo_sensor_world.launch.py',
            ])
        ])
    )

    spawn_robot = TimerAction(
        period=3.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('gazebo'),
                    'launch',
                    'spawn_robot.launch.py',
                ])
            ]),
            launch_arguments={
                'use_sim_time': 'true',
                'use_arm_control': use_arm_control,
                'use_robot_collision': use_robot_collision,
                'binding_tip_xyz': binding_tip_xyz,
            }.items(),
        )],
    )

    motion_bridge = TimerAction(
        period=5.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('gazebo'),
                    'launch',
                    'motion_bridge.launch.py',
                ])
            ]),
            launch_arguments={'use_sim_time': 'true'}.items(),
        )],
    )

    arm_control = TimerAction(
        period=7.0,
        condition=IfCondition(use_arm_control),
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('bringup'),
                    'launch',
                    'arm_control.launch.py',
                ])
            ]),
            launch_arguments={
                'use_sim_time': 'true',
                'start_arm_home': start_arm_home,
            }.items(),
        )],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_arm_control',
            default_value='false',
            description='Enable optional five-axis arm ros2_control.',
        ),
        DeclareLaunchArgument(
            'use_robot_collision',
            default_value='false',
            description='Enable approximate diagnostic robot collisions.',
        ),
        DeclareLaunchArgument(
            'start_arm_home',
            default_value='false',
            description='Send HOME after the arm controller starts.',
        ),
        DeclareLaunchArgument(
            'binding_tip_xyz',
            default_value='0 0 0.10',
            description='Binding tip position relative to tool0.',
        ),
        gazebo_world,
        spawn_robot,
        motion_bridge,
        arm_control,
    ])
