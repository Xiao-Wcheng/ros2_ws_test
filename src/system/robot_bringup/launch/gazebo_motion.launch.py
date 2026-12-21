from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gazebo_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('rebar_gazebo'),
                'launch',
                'gazebo_world.launch.py'
            ])
        ])
    )

    spawn_robot = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('rebar_gazebo'),
                        'launch',
                        'spawn_robot.launch.py'
                    ])
                ])
            )
        ]
    )

    motion_bridge = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('rebar_gazebo'),
                        'launch',
                        'motion_bridge.launch.py'
                    ])
                ])
            )
        ]
    )

    return LaunchDescription([
        gazebo_world,
        spawn_robot,
        motion_bridge
    ])
