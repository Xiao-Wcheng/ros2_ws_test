from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    full_system = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('robot_bringup'),
                'launch',
                'gazebo_sensor_motion.launch.py',
            ])
        ]),
        launch_arguments={
            'use_arm_control': 'true',
            'use_robot_collision': 'false',
            'start_arm_home': 'true',
        }.items(),
    )
    return LaunchDescription([full_system])
