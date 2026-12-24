from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, ExecuteProcess
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world_file = PathJoinSubstitution([
        FindPackageShare('rebar_gazebo'),
        'worlds',
        'rebar_field.world'
    ])

    return LaunchDescription([
        AppendEnvironmentVariable(
            name='GAZEBO_RESOURCE_PATH',
            value=FindPackageShare('rebar_gazebo'),
            prepend=True,
        ),
        ExecuteProcess(
            cmd=[
                'gazebo',
                '--verbose',
                '--pause',
                world_file,
                '-s', 'libgazebo_ros_init.so',
                '-s', 'libgazebo_ros_factory.so'
             
            ],
            output='screen'
        )
    ])
