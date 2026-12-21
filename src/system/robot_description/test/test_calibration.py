"""Exercise optional transforms and inertials without launching a ROS node."""

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
CONFIG = PACKAGE / 'config/assembly_calibration.yaml'
MODEL = PACKAGE / 'urdf/robot.urdf.xacro'
ENTITIES = ('binding_gun_link', 'd435i_mount_link', 'd435i_body_link')


@pytest.fixture
def calibration():
    return yaml.safe_load(CONFIG.read_text(encoding='utf-8'))


def expand(tmp_path, config):
    # Deliberately use a path with spaces and a quote, as in the CAD archive.
    path = tmp_path / "arm's calibration.yaml"
    path.write_text(yaml.safe_dump(config), encoding='utf-8')
    document = xacro.process_file(str(MODEL), mappings={
        'calibration_file': str(path),
        'controllers_file': str(PACKAGE / 'config/arm_controllers.yaml'),
    })
    return ET.fromstring(document.toxml())


def extra_frames(root):
    return [joint for joint in root.findall('joint')
            if joint.find('child').get('link') in ('arm_tip_ref', 'abc_tcp', 'camera_link')]


def extra_masses(root):
    return {name: root.find(f"link[@name='{name}']/inertial")
            for name in ENTITIES if root.find(f"link[@name='{name}']/inertial") is not None}


def test_missing_or_unverified_records_add_nothing(tmp_path, calibration):
    for config in (calibration, {}):
        root = expand(tmp_path, config)
        assert not extra_frames(root)
        assert not extra_masses(root)
        assert len(root.findall('link')) == 21


def test_abc_is_relative_to_arm_tip_only(tmp_path, calibration):
    calibration['tool0_to_arm_tip'].update(
        verified=True, xyz_m=[0, 0, 0.002], rpy_rad=[0, 0, 1.57])
    root = expand(tmp_path, calibration)
    assert len(extra_frames(root)) == 2
    for parent, child, xyz, rpy in (
        ('tool0', 'arm_tip_ref', [0, 0, 0.002], [0, 0, 1.57]),
        ('arm_tip_ref', 'abc_tcp', [0.009032, -0.010492, 0.275181], [0, 0, 0]),
    ):
        joint = root.find(f"joint/child[@link='{child}']/..")
        assert joint.get('type') == 'fixed'
        assert joint.find('parent').get('link') == parent
        assert list(map(float, joint.find('origin').get('xyz').split())) == xyz
        assert list(map(float, joint.find('origin').get('rpy').split())) == rpy
    assert not extra_masses(root)


def test_camera_bridge_does_not_create_driver_frames(tmp_path, calibration):
    calibration['d435i_body_to_camera'].update(
        verified=True, xyz_m=[0.02, 0, 0], rpy_rad=[0.1, 0.2, -0.1])
    root = expand(tmp_path, calibration)
    joint, = extra_frames(root)
    assert len(root.findall('link')) == 22
    assert joint.find('parent').get('link') == 'd435i_body_link'
    assert joint.find('child').get('link') == 'camera_link'
    assert list(map(float, joint.find('origin').get('rpy').split())) == [0.1, 0.2, -0.1]


@pytest.mark.parametrize('entity', ENTITIES)
def test_mass_and_tensor_are_loaded_for_one_body(tmp_path, calibration, entity):
    calibration['inertials'][entity].update(
        verified=True, mass_kg=0.15, com_m=[0, 0.001, -0.02],
        inertia_kg_m2=[0.002, 0.0001, -0.0002, 0.003, 0.0003, 0.004])
    root = expand(tmp_path, calibration)
    assert set(extra_masses(root)) == {entity}
    inertial = extra_masses(root)[entity]
    assert float(inertial.find('mass').get('value')) == 0.15
    assert list(map(float, inertial.find('origin').get('xyz').split())) == [0, 0.001, -0.02]
    assert {k: float(v) for k, v in inertial.find('inertia').attrib.items()} == {
        'ixx': 0.002, 'ixy': 0.0001, 'ixz': -0.0002,
        'iyy': 0.003, 'iyz': 0.0003, 'izz': 0.004,
    }
    assert not extra_frames(root)


@pytest.mark.parametrize('bad', [
    {'verified': True},
    {'verified': True, 'xyz_m': [0, 0], 'rpy_rad': [0, 0, 0]},
    {'verified': True, 'xyz_m': [0, 0, 0], 'rpy_rad': [0, float('nan'), 0]},
    {'verified': 'true', 'xyz_m': [0, 0, 0], 'rpy_rad': [0, 0, 0]},
])
def test_invalid_transform_is_rejected(tmp_path, calibration, bad):
    calibration['tool0_to_arm_tip'].update(bad)
    with pytest.raises(xacro.XacroException):
        expand(tmp_path, calibration)


@pytest.mark.parametrize('bad', [
    {'mass_kg': -1}, {'mass_kg': float('inf')}, {'mass_kg': True},
    {'com_m': None}, {'inertia_kg_m2': [1, 0, 0]},
    {'inertia_kg_m2': [1, 0, 0, 1, 0, 3]},
    {'inertia_kg_m2': [1, 0.9, 0, 1, 0, 1]},
])
def test_invalid_inertial_is_rejected(tmp_path, calibration, bad):
    record = calibration['inertials']['binding_gun_link']
    record.update(verified=True, mass_kg=0.2, com_m=[0, 0, 0],
                  inertia_kg_m2=[1, 0, 0, 1, 0, 1])
    record.update(bad)
    with pytest.raises(xacro.XacroException):
        expand(tmp_path, calibration)
