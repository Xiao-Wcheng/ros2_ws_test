"""Offline checks for the read-only observer, using the actual URDF limits."""

import importlib.util
import json
import math
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
DESCRIPTION = PACKAGE.parent / 'robot_description'
SPEC = importlib.util.spec_from_file_location(
    'arm_feedback_core', PACKAGE / 'scripts/arm_feedback_core.py')
core = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(core)
SAMPLE = json.loads((DESCRIPTION / 'test/data/rml63_iii_b.json').read_text(encoding='utf-8'))
NAMES = tuple(f'joint{i}' for i in range(1, 7))
ANGLES = [math.radians(q) for q in SAMPLE['pendant']['joint_deg']]
OK = 'mode=hardware moving=0 armed=0 fault=0 controller_busy=0 state=idle'
SOURCE = (b'status', b'joints')
NOW = 10_000_000_000


@pytest.fixture(scope='module')
def model():
    config = DESCRIPTION / 'config'
    robot = DESCRIPTION / 'urdf/robot.urdf.xacro'
    return xacro.process_file(str(robot), mappings={
        'arm_joint_profile': 'controller',
        'controllers_file': str(config / 'arm_controllers.yaml'),
        'calibration_file': str(config / 'assembly_calibration.yaml'),
    }).toxml()


@pytest.fixture
def feedback(model):
    return core.Feedback(model)


def test_pendant_radians_are_only_reordered_by_name(feedback):
    assert feedback.update(NAMES, ANGLES, NOW, NOW, NOW, SOURCE) is None
    feedback.status(OK, SOURCE, NOW)
    result = feedback.update(NAMES[::-1], ANGLES[::-1], NOW, NOW, NOW, SOURCE)
    assert result == ANGLES
    assert feedback.summary(NOW, NOW, SOURCE) == 'live'


@pytest.mark.parametrize('degrees', [-350, 350])
def test_wrist_turns_are_preserved(feedback, degrees):
    feedback.status(OK, SOURCE, NOW)
    q = ANGLES[:5] + [math.radians(degrees)]
    result = feedback.update(NAMES, q, NOW, NOW, NOW, SOURCE)
    assert result == q


@pytest.mark.parametrize('index, low, high', [
    (0, -178, 178), (1, -178, 178), (2, -178, 145),
    (3, -178, 178), (4, -178, 178), (5, -360, 360),
])
def test_reject_limits_violations_without_clipping(feedback, index, low, high):
    feedback.status(OK, SOURCE, NOW)
    for tick, degrees in enumerate([low, high, low - 0.001, high + 0.001]):
        q = ANGLES.copy()
        q[index] = math.radians(degrees)
        t = NOW + tick
        result = feedback.update(NAMES, q, t, t, t, SOURCE)
        if low <= degrees <= high:
            assert result == q
        else:
            assert result is None
            assert feedback.summary(t, t, SOURCE) == f'outside_display_limits_{NAMES[index]}'


@pytest.mark.parametrize('names,angles', [
    (NAMES[:-1], ANGLES), (NAMES, ANGLES[:-1]), (NAMES[:5] + ('joint1',), ANGLES),
    (NAMES, ANGLES[:5] + [math.nan]), (NAMES, ANGLES[:5] + [math.inf]),
    (NAMES, ANGLES[:5] + [7.0]), (NAMES[:5] + ('joint7',), ANGLES),
])
def test_bad_samples_are_dropped_atomically(feedback, names, angles):
    feedback.status(OK, SOURCE, NOW)
    assert feedback.update(names, angles, NOW, NOW, NOW, SOURCE) is None
    assert feedback.summary(NOW, NOW, SOURCE) != 'live'


@pytest.mark.parametrize('status', [
    OK.replace('hardware', 'mock'), OK.replace('fault=0', 'fault=1'),
    'mode=hardware', OK + ' error=32',
])
def test_untrusted_status_invalidates_prior_measurements(feedback, status):
    feedback.status(OK, SOURCE, NOW)
    assert feedback.update(NAMES, ANGLES, NOW, NOW, NOW, SOURCE)
    feedback.status(status, SOURCE, NOW + 1)
    assert feedback.update(NAMES, ANGLES, NOW + 1, NOW + 1, NOW + 1, SOURCE) is None
    assert feedback.summary(NOW + 1, NOW + 1, SOURCE) == 'not_healthy_hardware'


def test_expired_status_and_samples_do_not_replay(feedback):
    feedback.status(OK, SOURCE, NOW)
    assert feedback.update(NAMES, ANGLES, NOW + 1, NOW, NOW, SOURCE) is None
    assert feedback.update(NAMES, ANGLES, NOW - 500_000_001, NOW, NOW, SOURCE) is None
    assert feedback.update(NAMES, ANGLES, NOW, NOW, NOW, SOURCE)
    late = NOW + 500_000_001
    feedback.status(OK, SOURCE, late)
    assert feedback.summary(late, late, SOURCE) == 'sample_stale'
    assert feedback.update(NAMES, ANGLES, late, late, late, SOURCE)
    assert feedback.update(NAMES, ANGLES, late, late, late, SOURCE) is None
    assert feedback.update(NAMES, ANGLES, late - 1, late, late, SOURCE) is None
    assert feedback.update(NAMES, ANGLES, late + 1, late + 1, late * 2, SOURCE) is None
    assert feedback.summary(late + 1, late * 2, SOURCE) == 'status_stale'


def test_source_changes_require_new_hardware_status(feedback):
    feedback.status(OK, SOURCE, NOW)
    replacement = (b'status', b'other-joints')
    assert feedback.update(NAMES, ANGLES, NOW, NOW, NOW, replacement) is None
    feedback.status(OK, None, NOW)
    assert feedback.update(NAMES, ANGLES, NOW, NOW, NOW, SOURCE) is None
    feedback.status(OK, replacement, NOW)
    assert feedback.update(NAMES, ANGLES, NOW + 1, NOW + 1, NOW + 1, replacement)


def test_one_display_source_at_a_time(monkeypatch):
    # Exercise both launch branches without loading ROS or creating nodes.
    packages = {'robot_bringup': PACKAGE, 'robot_description': DESCRIPTION}
    modules = {
        'ament_index_python.packages': {'get_package_share_directory': packages.get},
        'launch': {'LaunchDescription': list},
        'launch.actions': {'DeclareLaunchArgument': None, 'OpaqueFunction': None},
        'launch.substitutions': {'LaunchConfiguration': None},
        'launch.conditions': {'IfCondition': None},
        'launch_ros.actions': {'Node': lambda **kwargs: kwargs},
        'launch_ros.parameter_descriptions': {'ParameterValue': lambda xml, value_type: xml},
    }
    for name, contents in modules.items():
        monkeypatch.setitem(sys.modules, name, SimpleNamespace(**contents))
    observe = runpy.run_path(str(PACKAGE / 'launch/arm_feedback.launch.py'))['observer']
    nodes = observe(SimpleNamespace(launch_configurations={'calibration_file': ''}))
    assert [node['executable'] for node in nodes] == ['robot_state_publisher', 'arm_feedback.py']
    assert nodes[0]['remappings'] == [('joint_states', '/display_joint_states')]
    assert nodes[0]['parameters'] == nodes[1]['parameters']
    model = ET.fromstring(nodes[0]['parameters'][1]['robot_description'])
    assert model.find('ros2_control') is None and model.find('gazebo') is None
    wrist_limit = model.find("joint[@name='joint6']/limit")
    assert float(wrist_limit.get('upper')) == pytest.approx(2 * math.pi)
    joints = model.findall('joint')
    movable = {j.get('name') for j in joints if j.get('type') != 'fixed'}
    assert movable == set(NAMES + core.CHASSIS_NAMES)
    links = {link.get('name') for link in model.findall('link')}
    parents = {j.find('child').get('link'): j.find('parent').get('link') for j in joints}
    assert len(parents) == len(joints) == len(links) - 1
    assert links - parents.keys() == {'base_footprint'}
    assert parents['base'] == parents['laser_link'] == 'base_footprint'
    assert parents['rml63_base_nominal'] == 'base'
    for i, name in enumerate(NAMES, 1):
        assert model.find(f"joint[@name='{name}']/child").get('link') == f'link{i}'
        assert parents[f'link{i}'] == ('rml63_base_nominal' if i == 1 else f'link{i - 1}')
    assert parents['tool0'] == 'link6'
    assert parents['d435i_mount_link'] == 'tool0'
    assert parents['binding_gun_link'] == parents['d435i_body_link'] == 'd435i_mount_link'
    for link in links:
        seen = set()
        while link != 'base_footprint':
            assert link not in seen
            seen.add(link)
            link = parents[link]
    rviz = yaml.safe_load((DESCRIPTION / 'config/assembly.rviz').read_text(encoding='utf-8'))
    manager = rviz['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] in links
    assert manager['Displays'][0]['Description Topic']['Value'] == '/robot_description'
    create = runpy.run_path(str(PACKAGE / 'launch/real_robot.launch.py'))['display_nodes']
    mount = yaml.safe_load((PACKAGE / 'config/real_robot.yaml').read_text(encoding='utf-8'))
    home = create(mount['real_executor']['ros__parameters'], '', 'home')
    assert home[1]['executable'] == 'joint_state_publisher'
    home_model = ET.fromstring(home[0]['parameters'][1]['robot_description'])
    assert float(home_model.find("joint[@name='joint6']/limit").get('upper')) == pytest.approx(6.28)
    zeros = home[1]['parameters'][1]
    assert set(zeros) == {f'zeros.{name}' for name in NAMES}
    assert zeros['zeros.joint6'] == pytest.approx(-0.06947522778610349)


def test_observer_does_not_republish_stale_arm_or_synthesize_home(feedback, monkeypatch):
    # Replace only the ROS transport. Exercise the real timer and callbacks
    # without initializing middleware, opening sockets or starting devices.
    modules = {
        'rclpy': {}, 'rclpy.node': {'Node': object},
        'std_msgs.msg': {'String': SimpleNamespace},
        'sensor_msgs.msg': {
            'JointState': lambda **kw: SimpleNamespace(header=SimpleNamespace(), **kw)},
    }
    for name, contents in modules.items():
        monkeypatch.setitem(sys.modules, name, SimpleNamespace(**contents))
    monkeypatch.setitem(sys.modules, 'arm_feedback_core', core)
    script = runpy.run_path(str(PACKAGE / 'scripts/arm_feedback.py'))
    assert script['DISPLAY'] == '/display_joint_states'
    assert script['STATUS'] == '/arm/status'
    assert script['JOINTS'] == '/arm/joint_states'
    cls = script['ArmDisplay']
    node = cls.__new__(cls)
    node.feedback, node.previous = feedback, None
    now = SimpleNamespace(nanoseconds=NOW, to_msg=lambda: 'timer')
    node.get_clock = lambda: SimpleNamespace(now=lambda: now)
    node.get_logger = lambda: SimpleNamespace(info=lambda _: None, warning=lambda _: None)
    node.get_publishers_info_by_topic = lambda topic: [
        SimpleNamespace(node_name='arm', node_namespace='/', endpoint_gid=topic.encode())]
    node.count_publishers = lambda _: 1
    states, status = [], []
    node.output = SimpleNamespace(publish=states.append)
    node.health = SimpleNamespace(publish=status.append)
    stamp = SimpleNamespace(sec=10, nanosec=0)
    message = SimpleNamespace(
        header=SimpleNamespace(stamp=stamp), name=NAMES[::-1], position=ANGLES[::-1])
    node.on_sample(message)
    node.report()
    node.on_status(SimpleNamespace(data=OK))
    node.on_sample(message)
    now.nanoseconds += 600_000_000
    node.report()
    assert [state.name for state in states] == [
        list(core.CHASSIS_NAMES), list(NAMES), list(core.CHASSIS_NAMES)]
    assert states[1].position == ANGLES
    assert states[1].header.stamp is stamp
    assert 'state=sample_stale' in status[-1].data
    node.count_publishers = lambda _: 2
    node.report()
    assert len(states) == 3
    assert 'state=display_publisher_conflict' in status[-1].data
