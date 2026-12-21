"""ROS 2 Humble compatibility entry point for the driver's built-in defaults."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    source = PythonLaunchDescriptionSource(str(Path(__file__).with_name('ydlidar_launch.py')))
    return LaunchDescription([
        IncludeLaunchDescription(
            source,
            launch_arguments={'params_file': LaunchConfiguration('params_file', default='')}.items(),
        ),
    ])
