"""One-command Gazebo + SLAM + orthogonal avoidance acceptance demo."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    demo_coverage = PathJoinSubstitution([
        FindPackageShare('rebar_coverage'),
        'config',
        'coverage_navigation_demo.yaml',
    ])
    obstacle_sdf = PathJoinSubstitution([
        FindPackageShare('rebar_gazebo'),
        'models',
        'navigation_test_obstacle.sdf',
    ])

    full_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('robot_bringup'),
                'launch',
                'gazebo_mapping.launch.py',
            ])
        ]),
        launch_arguments={
            'use_arm_control': 'true',
            'start_arm_home': 'true',
            'rviz': 'true',
            'coverage_config': demo_coverage,
        }.items(),
    )

    # The obstacle is deliberately compact and sits on the first +Y leg.
    # It is far enough from the spawn pose for a visible approach, while the
    # 3 m leg leaves enough room to return safely to the original segment.
    obstacle = TimerAction(
        period=4.0,
        actions=[Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            name='spawn_navigation_test_obstacle',
            output='screen',
            arguments=[
                '-entity', 'navigation_test_obstacle',
                '-file', obstacle_sdf,
                '-x', '0.375',
                '-y', '2.20',
                '-z', '0.0',
            ],
        )],
    )

    return LaunchDescription([full_stack, obstacle])
