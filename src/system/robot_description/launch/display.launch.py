"""Display the model at the configured simulation HOME without commanding hardware."""
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


def display_zeros(path):
    params = yaml.safe_load(path.read_text(encoding='utf-8'))['arm_home_publisher']['ros__parameters']
    joints, positions = params['joint_names'], params['positions']
    if len(joints) != len(positions) or len(set(joints)) != len(joints):
        raise ValueError('Invalid HOME joint names or positions')
    return {f'zeros.{j}': float(q) for j, q in zip(joints, positions)}


def rviz_visuals(xml):
    """Work around Humble RobotModel reusing the first material for all visuals.

    Preserve every visual's local origin. Only the preview has these identity
    children. The source URDF, simulator, hardware and TCP chain stay untouched.
    """
    root = ET.fromstring(xml)
    for link in root.findall('link'):
        name = link.get('name')
        for index, visual in enumerate(link.findall('visual')[1:], 1):
            child = f'{name}__rviz_color_{index}'
            link.remove(visual)
            ET.SubElement(root, 'link', name=child).append(visual)
            joint = ET.SubElement(root, 'joint', name=f'{child}_fixed', type='fixed')
            ET.SubElement(joint, 'parent', link=name)
            ET.SubElement(joint, 'child', link=child)
    return ET.tostring(root, encoding='unicode')


def generate_launch_description():
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription, Substitution
    from launch.actions import DeclareLaunchArgument
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue
    import xacro

    package = Path(get_package_share_directory('robot_description'))
    zeros = display_zeros(package / 'config/arm_home.yaml')
    calibration = LaunchConfiguration('calibration_file')

    class PreviewModel(Substitution):
        def perform(self, context):
            model = xacro.process_file(str(package / 'urdf/robot.urdf.xacro'), mappings={
                'use_arm_control': 'false',
                'use_robot_collision': 'false',
                'calibration_file': calibration.perform(context),
            })
            return rviz_visuals(model.toxml())

        def describe(self):
            return 'G-Robot multicolor display model'

    robot_description = ParameterValue(PreviewModel(), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'calibration_file',
            default_value=str(package / 'config/assembly_calibration.yaml'),
            description='Absolute path to the assembly calibration YAML.',
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            parameters=[{'robot_description': robot_description}, zeros],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', str(package / 'config/assembly.rviz')],
            output='screen',
        ),
    ])
