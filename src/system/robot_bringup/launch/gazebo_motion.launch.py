"""Keep the historical command on the same unpaused, scan-equipped simulation."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    entry = PathJoinSubstitution([
        FindPackageShare('robot_bringup'), 'launch', 'gazebo_sensor_motion.launch.py',
    ])
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(entry)),
    ])
