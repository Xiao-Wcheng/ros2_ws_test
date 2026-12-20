"""One real-cart entry: X2, filter, laser odom, map, PLC, stepped executor."""

from pathlib import Path
import xml.etree.ElementTree as ET
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def display_description(mount):
    """Reuse the simulation model and HOME values; adapt only the TF mounting."""
    share = Path(get_package_share_directory('description'))
    doc = xacro.process_file(str(share / 'urdf/robot.urdf.xacro'), mappings={
        'use_arm_control': 'false', 'use_robot_collision': 'false'})
    robot = ET.fromstring(doc.toxml())
    # Ground projection and CAD origin match the verified simulation (0.315 m).
    ET.SubElement(robot, 'link', name='base_footprint')
    joint = ET.SubElement(robot, 'joint', name='ground_to_base', type='fixed')
    ET.SubElement(joint, 'parent', link='base_footprint')
    ET.SubElement(joint, 'child', link='base')
    ET.SubElement(joint, 'origin', xyz='0 0 0.315', rpy='0 0 0')
    laser = robot.find("joint[@name='base_to_laser_joint']")
    laser.find('parent').set('link', 'base_footprint')
    laser.find('origin').set('xyz', ' '.join(str(mount[k]) for k in
                                          ('laser_x_m', 'laser_y_m', 'laser_z_m')))
    laser.find('origin').set('rpy', f"0 0 {mount['laser_yaw_rad']}")
    # These are a display model, not simulator or hardware controllers.
    for element in list(robot):
        if element.tag in ('gazebo', 'ros2_control'):
            robot.remove(element)
    home = yaml.safe_load((share / 'config/arm_home.yaml').read_text(encoding='utf-8'))
    home = home['arm_home_publisher']['ros__parameters']
    zeros = {f'zeros.{name}': float(position) for name, position in
             zip(home['joint_names'], home['positions'])}
    return ET.tostring(robot, encoding='unicode'), zeros


def start_nodes(context):
    value = lambda name: context.launch_configurations[name]
    config = Path(value('config')).expanduser()
    settings = yaml.safe_load(config.read_text(encoding='utf-8'))
    mount = settings['real_executor']['ros__parameters']
    port = value('port').strip() or settings['ydlidar_ros2_driver_node']['ros__parameters']['port']
    plc_ip = value('plc_ip').strip() or settings['s7_plc_bridge']['ros__parameters']['plc_ip']
    if not port or not plc_ip:
        raise ValueError('Specify the lidar port and PLC address in the config or launch arguments')
    visual_scan = '/scan_stationary' if mount.get('stationary_scan_mode', False) else '/scan'
    share = Path(get_package_share_directory('rebar_navigation'))
    common = {'use_sim_time': False}
    model, home = display_description(mount)
    model_parameters = {'robot_description': ParameterValue(model, value_type=str)}
    execution = {}
    if value('direction'):
        execution['start_longitudinal_direction'] = value('direction')
    for name in ('length_m', 'max_lateral_offset_m'):
        if value(name):
            execution[name] = float(value(name))
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', parameters=[common, model_parameters],
             remappings=[('joint_states', '/display_joint_states')], output='screen'),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             name='display_joint_states', parameters=[common, home, {'rate': 10}],
             remappings=[('joint_states', '/display_joint_states')], output='screen'),
        Node(package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
             name='ydlidar_ros2_driver_node', parameters=[str(config), common, {'port': port}],
             remappings=[('scan', '/scan_raw')], output='screen'),
        Node(package='gazebo', executable='lidar_self_filter.py', name='lidar_self_filter',
             parameters=[str(config), common], output='screen'),
        Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
             name='rf2o_laser_odometry', parameters=[str(config), common,
                 {'odom_topic': '/odom_lidar', 'odom_frame_id': 'odom_lidar',
                  'publish_tf': False}], output='screen'),
        # Occupancy mapping follows measured rail-axis odometry. Do not let
        # SLAM introduce another free XY/yaw correction from a wobbling lidar.
        Node(package='slam_toolbox', executable='sync_slam_toolbox_node',
             name='slam_toolbox', parameters=[str(share / 'config/slam_mapping.yaml'), common,
                 {'enable_interactive_mode': False, 'min_laser_range': 0.12,
                  'use_scan_matching': False, 'do_loop_closing': False,
                  'scan_topic': visual_scan,
                  # Karto uses count > min_pass_through. Show observed cells
                  # from the first scan, even while the cart remains idle.
                  'min_pass_through': 0,
                  'minimum_time_interval': 0.5, 'minimum_travel_distance': 0.05,
                  'minimum_travel_heading': 0.10, 'transform_timeout': 0.5}], output='screen'),
        Node(package='cart_control', executable='s7_plc_bridge', name='s7_plc_bridge',
             parameters=[str(config), common, {'plc_ip': plc_ip, 'manual_mode': False}], output='screen'),
        Node(package='rebar_navigation', executable='execute_real', name='real_executor',
             parameters=[str(config), common, execution], output='screen'),
    ]
    if value('rviz') == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', name='real_rviz',
                          arguments=['-d', str(share / 'rviz/real_robot.rviz')], parameters=[common],
                          remappings=[('/scan', visual_scan)]))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('rebar_navigation'))
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(share / 'config/real_robot.yaml')),
        DeclareLaunchArgument('port', default_value='', description='Lidar port, empty uses YAML'),
        DeclareLaunchArgument('plc_ip', default_value='', description='PLC address, empty uses YAML'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('direction', default_value='', choices=['', '+Y', '-Y'],
                              description='Body Y direction; empty uses the YAML value'),
        DeclareLaunchArgument('length_m', default_value='',
                              description='Longitudinal route length in metres; empty uses YAML'),
        DeclareLaunchArgument('max_lateral_offset_m', default_value='',
                              description='Offset from route in metres, 0 forbids lateral detours, empty uses YAML'),
        OpaqueFunction(function=start_nodes),
    ])
