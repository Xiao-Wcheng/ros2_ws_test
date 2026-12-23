"""Navigation-facing URDF/Xacro contract tests for the binding robot."""

from pathlib import Path
import math
import xml.etree.ElementTree as ET


GAZEBO = Path(__file__).resolve().parents[1]
DESCRIPTION = GAZEBO.parents[1] / 'system' / 'robot_description'


def _macro_body(path: Path, macro_name: str):
    root = ET.parse(path).getroot()
    namespace = {'xacro': 'http://www.ros.org/wiki/xacro'}
    macro = root.find(f"xacro:macro[@name='{macro_name}']", namespace)
    assert macro is not None
    return macro


def test_active_robot_xacro_uses_sensor_and_gazebo_macros():
    text = (DESCRIPTION / 'urdf/robot.urdf.xacro').read_text(encoding='utf-8')
    assert 'components/sensors.xacro' in text
    assert 'gazebo/gazebo_properties.xacro' in text
    assert 'gazebo/gazebo_sensors.xacro' in text
    assert '<xacro:binding_robot_sensors' in text
    assert '<xacro:binding_robot_gazebo_sensors/>' in text


def test_laser_joint_keeps_verified_zero_degree_direction_and_height():
    macro = _macro_body(
        DESCRIPTION / 'urdf/components/sensors.xacro',
        'binding_robot_sensors',
    )
    joint = macro.find("joint[@name='base_to_laser_joint']")
    assert joint is not None
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == 'base'
    assert joint.find('child').get('link') == 'laser_link'
    origin = joint.find('origin')
    xyz = tuple(float(v) for v in origin.get('xyz').split())
    rpy = tuple(float(v) for v in origin.get('rpy').split())
    assert xyz == (-0.14, 0.0, 0.285)
    assert math.isclose(rpy[2], math.pi / 2.0, abs_tol=1e-9)


def test_gazebo_laser_is_full_360_degree_720_sample_scan():
    macro = _macro_body(
        DESCRIPTION / 'urdf/gazebo/gazebo_sensors.xacro',
        'binding_robot_gazebo_sensors',
    )
    sensor = macro.find("gazebo[@reference='laser_link']/sensor")
    assert sensor is not None
    horizontal = sensor.find('ray/scan/horizontal')
    assert horizontal.findtext('samples') == '720'
    assert math.isclose(float(horizontal.findtext('min_angle')), -math.pi, abs_tol=1e-9)
    assert math.isclose(float(horizontal.findtext('max_angle')), math.pi, abs_tol=1e-9)
    ranges = sensor.find('ray/range')
    assert math.isclose(float(ranges.findtext('min')), 0.08)
    assert math.isclose(float(ranges.findtext('max')), 8.0)
    plugin = sensor.find("plugin[@filename='libgazebo_ros_ray_sensor.so']")
    assert plugin is not None
    assert plugin.findtext('frame_name') == 'laser_link'


def test_navigation_ground_frame_is_separate_from_3d_model_root():
    text = (GAZEBO / 'launch/motion_bridge.launch.py').read_text(encoding='utf-8')
    assert 'static_transform_publisher' not in text
    source = (GAZEBO / 'scripts/gazebo_motion_bridge.py').read_text()
    assert "self.base_frame = 'base_footprint'" in source
    assert "body.child_frame_id = 'base'" in source


def test_active_robot_has_no_world_fixed_joint_that_can_lock_the_chassis():
    component_text = '\n'.join(
        path.read_text(encoding='utf-8')
        for path in (DESCRIPTION / 'urdf/components').glob('*.xacro')
    )
    assert '<link name="world"' not in component_text
    assert '<parent link="world"' not in component_text
