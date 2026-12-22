"""Launch slam_toolbox mapping for the binding robot."""

from pathlib import Path
import runpy

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory('robot_navigation'))
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('rviz')
    description = Path(get_package_share_directory('robot_description'))
    viewer = runpy.run_path(str(description / 'launch/display.launch.py'))

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        viewer['rviz_render_argument'](),
        Node(
            package='slam_toolbox',
            executable='sync_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                str(share / 'config' / 'slam_mapping.yaml'),
                {'use_sim_time': use_sim_time},
            ],
        ),
        viewer['rviz_action'](
            share / 'rviz/robot_navigation.rviz', name='robot_navigation_rviz',
            condition=IfCondition(use_rviz),
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
