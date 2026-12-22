"""Observe a separately running hardware /arm driver, without starting devices."""

from pathlib import Path
import runpy

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
import yaml


def observer(context):
    share = Path(get_package_share_directory('robot_bringup'))
    config = yaml.safe_load((share / 'config/real_robot.yaml').read_text(encoding='utf-8'))
    mount = config['real_executor']['ros__parameters']
    display = runpy.run_path(str(share / 'launch/real_robot.launch.py'))['display_nodes']
    return display(mount, context.launch_configurations['calibration_file'], 'hardware')


def generate_launch_description():
    package = Path(get_package_share_directory('robot_description'))
    preview = runpy.run_path(str(package / 'launch/display.launch.py'))['preview_rviz']
    return LaunchDescription([
        DeclareLaunchArgument('calibration_file', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=observer),
        *preview(package, name='arm_display_rviz', condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
