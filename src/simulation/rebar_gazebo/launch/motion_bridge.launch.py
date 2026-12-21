from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('rebar_pitch_m', default_value='0.15'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use Gazebo /clock for timers and timestamps.'
        ),
        Node(
            package='rebar_gazebo',
            executable='gazebo_motion_bridge.py',
            name='gazebo_motion_bridge',
            parameters=[{
                'use_sim_time': use_sim_time,
                'rebar_pitch_m': ParameterValue(LaunchConfiguration('rebar_pitch_m'), value_type=float),
            }],
            output='screen'
        ),

        # 二维导航坐标位于地面；
        # 真实机器人模型根坐标 base 位于地面上方 0.315 m。
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_footprint_to_base_tf',
            arguments=[
                '0', '0', '0.315',
                '0', '0', '0',
                'base_footprint',
                'base',
            ],
            output='screen'
        )
    ])
