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
        )
    ])
