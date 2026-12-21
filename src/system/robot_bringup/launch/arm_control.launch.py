from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    start_arm_home = LaunchConfiguration('start_arm_home')
    home_config = PathJoinSubstitution([
        FindPackageShare('robot_description'),
        'config',
        'arm_home.yaml',
    ])

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60',
        ],
        output='screen',
    )

    arm_controller = TimerAction(
        period=1.5,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'arm_controller',
                '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '60',
            ],
            output='screen',
        )],
    )

    arm_home = TimerAction(
        period=5.0,
        condition=IfCondition(start_arm_home),
        actions=[Node(
            package='robot_bringup',
            executable='arm_home.py',
            name='arm_home_publisher',
            parameters=[
                home_config,
                {'use_sim_time': use_sim_time},
            ],
            output='screen',
        )],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use Gazebo simulation time.',
        ),
        DeclareLaunchArgument(
            'start_arm_home',
            default_value='true',
            description='Send the configured arm HOME trajectory after startup.',
        ),
        joint_state_broadcaster,
        arm_controller,
        arm_home,
    ])
