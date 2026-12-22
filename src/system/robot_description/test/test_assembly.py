"""Exercise the assembled URDF without starting ROS, Gazebo or hardware."""
import itertools
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro
import yaml

PKG = Path(__file__).resolve().parents[1]
URDF = PKG / 'urdf'
HOME = yaml.safe_load((PKG / 'config/arm_home.yaml').read_text())['arm_home_publisher']['ros__parameters']


def model(**args):
    defaults = dict(controllers_file=str(PKG / 'config/arm_controllers.yaml'),
                    calibration_file=str(PKG / 'config/assembly_calibration.yaml'))
    doc = xacro.process_file(str(URDF / 'robot.urdf.xacro'), mappings={**defaults, **args})
    return ET.fromstring(doc.toxml())


def pose(origin):
    m = np.eye(4)
    if origin is None:
        return m
    r, p, y = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
    cr, cp, cy = np.cos([r, p, y])
    sr, sp, sy = np.sin([r, p, y])
    m[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                 [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                 [-sp, cp*sr, cp*cr]]
    m[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
    return m


def home_fk(robot):
    angles = dict(zip(HOME['joint_names'], HOME['positions']))
    frames = {'base': np.eye(4)}
    todo = list(robot.findall('joint'))
    while todo:
        j = next(item for item in todo if item.find('parent').get('link') in frames)
        todo.remove(j)
        frame = frames[j.find('parent').get('link')] @ pose(j.find('origin'))
        if j.get('name') in angles:
            assert j.find('axis').get('xyz') == '0 0 1'
            angle = angles[j.get('name')]
            frame = frame @ pose(ET.Element('origin', rpy=f'0 0 {angle}'))
        name = j.find('child').get('link')
        assert name not in frames
        frames[name] = frame
    assert set(frames) == {link.get('name') for link in robot.findall('link')}
    return frames


def test_home_position_is_inside_official_limits():
    arm = model()
    for name, q in zip(HOME['joint_names'], HOME['positions']):
        joint = arm.find(f".//joint[@name='{name}']")
        assert joint.get('type') == 'revolute', name
        lo, hi = [float(joint.find('limit').get(k)) for k in ('lower', 'upper')]
        assert lo <= q <= hi and lo <= 0 <= hi and hi-lo <= (4 if name == 'joint6' else 2)*math.pi, name


@pytest.mark.parametrize('control,collision', itertools.product(('false','true'),repeat=2))
def test_variants(control, collision):
    robot = model(use_robot_collision=collision, use_arm_control=control)
    frames = home_fk(robot)
    assert len(frames) == 38
    assert bool(robot.findall('.//collision')) == (collision == 'true')
    assert bool(robot.findall('ros2_control')) == (control == 'true')
    if control == 'true':
        controls = [j.get('name') for j in robot.findall('ros2_control/joint')
                    if j.find('command_interface') is not None]
        assert controls == HOME['joint_names']
    np.testing.assert_allclose(frames['binding_tip_link'][:3, 3]*1000,
                               [701.845, -19.047, 79.681], atol=0.002)
    np.testing.assert_allclose(frames['binding_jaw_center_link'][:3, 3]*1000,
                               [702.545, -18.742, 104.669], atol=0.002)
    for mesh in robot.iter('mesh'):
        filename = mesh.get('filename')
        assert filename.startswith('package://robot_description/')
        assert (PKG / filename.split('robot_description/', 1)[1]).is_file()


def test_tip_override_moves_jaw_in_tool_direction():
    frames = home_fk(model(binding_tip_xyz='0.004 -0.002 0.046'))
    tip = frames['binding_tip_link']
    jaw = frames['binding_jaw_center_link']
    offset = np.linalg.inv(tip) @ jaw
    np.testing.assert_allclose(offset[:3, 3], [0, 0, -0.025], atol=1e-8)
    np.testing.assert_allclose(offset[:3, :3], np.eye(3), atol=1e-8)


def test_display_home_yaml():
    import runpy
    # Evaluate the pure loader without any ROS processes.
    load_home = runpy.run_path(str(PKG / 'launch/display.launch.py'))['display_zeros']
    zeros = load_home(PKG / 'config/arm_home.yaml')
    assert zeros == {f'zeros.{n}': v for n, v in zip(HOME['joint_names'], HOME['positions'])}
    assert math.isclose(zeros['zeros.joint6'], -0.06947522778610349)


@pytest.mark.parametrize('name,collision',[('robot.urdf','true'),('robot_full_abs.urdf','false')])
def test_static_snapshots_follow_active_geometry(name, collision):
    def contract(node):
        return (node.tag, dict(node.attrib), [contract(child) for child in node])
    def components(root):
        return {(node.tag, node.get('name')):contract(node) for node in root
                if node.tag in ('joint','link','material')}
    assert components(ET.parse(URDF / name).getroot()) == components(model(use_robot_collision=collision))


def test_standalone_rviz_shows_robot_in_its_root_frame():
    display = (PKG / 'launch/display.launch.py').read_text()
    assert "'-d'" in display and 'config/assembly.rviz' in display
    config = yaml.safe_load((PKG / 'config/assembly.rviz').read_text())['Visualization Manager']
    model_urdf = model()
    children = {elem.get('link') for elem in model_urdf.findall('joint/child')}
    root = {link.get('name') for link in model_urdf.findall('link')} - children
    assert {config['Global Options']['Fixed Frame']} == root == {'base'}
    robot, = [d for d in config['Displays'] if d['Class'] == 'rviz_default_plugins/RobotModel']
    assert robot['Enabled'] and robot['Visual Enabled']
    assert robot['Description Source'] == 'Topic'
    assert robot['Description Topic']['Value'] == '/robot_description'
    assert robot['Description Topic']['Durability Policy'] == 'Transient Local'


def test_display_each_color_has_its_own_visual_link():
    import runpy
    xml = model()
    view = runpy.run_path(str(PKG / 'launch/display.launch.py'))['rviz_visuals']
    display = ET.fromstring(view(ET.tostring(xml, encoding='unicode')))
    assert all(len(link.findall('visual')) <= 1 for link in display.findall('link'))
    assert len(display.findall('link/visual')) == len(xml.findall('link/visual'))
    original, rendered = home_fk(xml), home_fk(display)
    for name in original:
        np.testing.assert_allclose(rendered[name], original[name], atol=1e-10)
    for link in xml.findall('link'):
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                continue
            owners = [(parent, v) for parent in display.findall('link') for v in parent.findall('visual')
                      if v.find('geometry/mesh') is not None and
                      v.find('geometry/mesh').get('filename') == mesh.get('filename')]
            assert any(v.find('material').get('name') == visual.find('material').get('name')
                       and np.allclose(rendered[parent.get('name')] @ pose(v.find('origin')),
                                       original[link.get('name')] @ pose(visual.find('origin')))
                       for parent, v in owners)


def test_photographed_bracket_index_is_independent_of_joint6_home():
    frames = home_fk(model())
    flange = np.linalg.inv(frames['link6'])
    np.testing.assert_allclose(flange @ frames['tool0'], np.eye(4), atol=1e-12)
    # The camera sits behind the printed plate. Rotating the whole wrist
    # cannot compensate for the wrong bolt pattern index in flange coordinates.
    for name, xyz_mm in [
        ('d435i_body_link', [-0.238, -135.982, 20.170]),
        ('binding_tip_link', [2.816, -11.131, 303.390]),
        ('binding_jaw_center_link', [2.816, -11.131, 278.390]),
    ]:
        pose_in_flange = flange @ frames[name]
        np.testing.assert_allclose(pose_in_flange[:3, 3] * 1000, xyz_mm, atol=0.002)
    assert frames['d435i_body_link'][1, 3] > frames['link6'][1, 3]
