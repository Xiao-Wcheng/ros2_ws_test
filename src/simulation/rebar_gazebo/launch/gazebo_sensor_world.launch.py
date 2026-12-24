from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, ExecuteProcess
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world_file = PathJoinSubstitution([
        FindPackageShare('rebar_gazebo'),
        'worlds',
        'rebar_field.world',
    ])

    # package://robot_description/... 需要让 Gazebo 搜索 robot_description
    # 软件包所在的 share 根目录。
    description_resource_root = PathJoinSubstitution([
        FindPackageShare('robot_description'),
        '..',
    ])

    return LaunchDescription([
        AppendEnvironmentVariable(
            name='GAZEBO_RESOURCE_PATH',
            value=FindPackageShare('rebar_gazebo'),
            prepend=True,
        ),
        AppendEnvironmentVariable(
            name='GAZEBO_MODEL_PATH',
            value=description_resource_root,
            prepend=True,
        ),

        ExecuteProcess(
            cmd=[
                'gazebo',
                '--verbose',
                world_file,
                '-s', 'libgazebo_ros_init.so',
                '-s', 'libgazebo_ros_factory.so',
            ],
            output='screen',
        ),
    ])
