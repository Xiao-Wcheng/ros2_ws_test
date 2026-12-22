"""Display the model at the configured simulation HOME without commanding hardware."""
from pathlib import Path
import shutil
import subprocess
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


def rviz_environment(mode, environment):
    """Select the renderer for the RViz child without changing ROS or the desktop."""
    software = {'__GLX_VENDOR_LIBRARY_NAME': 'mesa', 'LIBGL_ALWAYS_SOFTWARE': '1'}
    if mode == 'software':
        return software
    if mode == 'system' or not environment.get('DISPLAY'):
        return {}
    probe = shutil.which('glxinfo', path=environment.get('PATH'))
    if not probe:
        return {}  # mesa-utils is optional. The explicit override still works.

    def usable(extra):
        try:
            result = subprocess.run(
                [probe, '-B'], env={**environment, **extra, 'LC_ALL': 'C'},
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=3,
                check=False)
        except (OSError, subprocess.TimeoutExpired):
            return False
        return result.returncode == 0 and b'OpenGL version string:' in result.stdout

    if usable({}):
        return {}
    if usable(software):
        return software
    raise RuntimeError(
        'RViz cannot create an OpenGL context (GLX) with the system driver or Mesa. '
        'Check glxinfo -B in the desktop terminal, or pass rviz_render:=system '
        'to bypass this probe and see the native RViz error.')


def rviz_render_argument():
    from launch.actions import DeclareLaunchArgument
    return DeclareLaunchArgument(
        'rviz_render', default_value='auto', choices=['auto', 'system', 'software'],
        description='Probe GLX, use the system driver, or force Mesa for RViz only.',
    )


def rviz_action(config, *, name, condition=None, close_preview=False, **options):
    """Only a dedicated viewer owns the lifetime of its launch session."""
    from launch.actions import LogInfo, OpaqueFunction, Shutdown
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node

    def start_rviz(context):
        mode = LaunchConfiguration('rviz_render').perform(context)
        try:
            overrides = rviz_environment(mode, context.environment)
        except RuntimeError as error:
            if close_preview:
                raise
            return [LogInfo(msg=f'Skipping optional RViz. {error} Other nodes remain active.')]
        actions = []
        if overrides:
            actions.append(LogInfo(msg=(
                'RViz: system GLX probe failed, using Mesa software rendering.'
                if mode == 'auto' else 'RViz: using Mesa software rendering.')))
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            name=name,
            arguments=['-d', str(config)],
            additional_env=overrides,
            on_exit=[Shutdown(reason='RViz closed')] if close_preview else None,
            **options,
            output='screen',
        ))
        return actions

    return OpaqueFunction(function=start_rviz, condition=condition)


def preview_rviz(package, name='rviz2', condition=None):
    """Configure RViz for the slider preview or the read-only feedback viewer."""
    return [
        rviz_render_argument(),
        rviz_action(package / 'config/assembly.rviz', name=name, condition=condition,
                    close_preview=True),
    ]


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
                'chassis_pose': LaunchConfiguration('chassis_pose').perform(context),
                'chassis_slide_mm': LaunchConfiguration('chassis_slide_mm').perform(context),
                'chassis_lift_mm': LaunchConfiguration('chassis_lift_mm').perform(context),
                'show_nominal_abc': LaunchConfiguration('show_nominal_abc').perform(context),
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
            'show_nominal_abc', default_value='false', choices=['true', 'false'],
            description='Show abc_tcp_nominal assuming tool0 and Arm_Tip align if unverified.',
        ),
        DeclareLaunchArgument(
            'chassis_pose', default_value='joints', choices=['joints', 'snapshot', 'step'],
            description='Movable supports, fixed inspection pose, or the BZ-00 STEP reference.',
        ),
        DeclareLaunchArgument(
            'chassis_slide_mm', default_value='0',
            description='Snapshot only. Synchronized carriage shift in mm, -100 to 100.',
        ),
        DeclareLaunchArgument(
            'chassis_lift_mm', default_value='0',
            description='Snapshot only. Downward rod extension in mm, 0 to 100.',
        ),
        DeclareLaunchArgument(
            'calibration_file',
            default_value=str(package / 'config/assembly_calibration.yaml'),
            description='Absolute path to the assembly calibration YAML.',
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            remappings=[('joint_states', '/preview_joint_states')],
            parameters=[{'robot_description': robot_description}, zeros],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            remappings=[('joint_states', '/preview_joint_states')],
            parameters=[{'robot_description': robot_description}],
        ),
        *preview_rviz(package),
    ])
