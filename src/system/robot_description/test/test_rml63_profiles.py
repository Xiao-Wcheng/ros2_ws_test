"""Keep feedback limits, controller winding, and dynamic diagnostics separate."""
import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pytest
import xacro
import yaml

PKG = Path(__file__).resolve().parents[1]


def model(**kwargs):
    settings = {key: str(PKG / 'config' / name) for key, name in [
        ('calibration_file', 'assembly_calibration.yaml'), ('controllers_file', 'arm_controllers.yaml')]}
    src = PKG / 'urdf/robot.urdf.xacro'
    return ET.fromstring(xacro.process_file(str(src), mappings={**settings, **kwargs}).toxml())


def test_controller_profile_preserves_winding_in_the_pendant_convention():
    robot = model(arm_joint_profile='controller')
    for i, expected in enumerate([(-178, 178), (-178, 178), (-178, 145),
                                  (-178, 178), (-178, 178), (-360, 360)]):
        lim = robot.find(f"joint[@name='joint{i+1}']/limit")
        raw = np.array([float(lim.get(k)) for k in ('lower', 'upper')])
        np.testing.assert_allclose(np.degrees(raw), expected, atol=1e-8, rtol=0)
        assert float(lim.get('effort')) == (60, 60, 30, 30, 10, 10)[i]
        assert np.isclose(float(lim.get('velocity')), np.deg2rad(180 if i < 2 else 225))
    assert not robot.findall('ros2_control')


def test_vendor_xacro_limits_and_separate_simulation_speed_cap():
    # Values from rm_description/urdf/rml_63.urdf.xacro, base_link_III and Link6.
    for robot, speed in [(model(), 3.14), (model(use_arm_control='true'), 1.0)]:
        for i in range(1, 7):
            lim = robot.find(f"joint[@name='joint{i}']/limit")
            assert float(lim.get('lower')) == (-6.28 if i == 6 else -3.106)
            assert float(lim.get('upper')) == {3: 2.5307, 6: 6.28}.get(i, 3.106)
            assert float(lim.get('velocity')) == speed
            assert float(lim.get('effort')) == (60, 60, 30, 30, 10, 10)[i-1]


@pytest.mark.parametrize('options', [
    dict(arm_joint_profile='other'),
    dict(arm_joint_profile='controller', use_arm_control='true'),
    dict(arm_physics='true'),
    dict(arm_physics='true', use_robot_collision='true', arm_joint_profile='controller'),
])
def test_incompatible_profiles_are_rejected(options):
    with pytest.raises(xacro.XacroException):
        model(**options)


def test_physics_requires_a_fixed_support_and_enables_arm_self_collision():
    robot, default = model(arm_physics='true', use_robot_collision='true'), model()
    assert robot.find("joint[@type='fixed']/parent[@link='world']") is not None
    assert default.find("link[@name='world']") is None
    for i in range(1, 7):
        assert robot.find(f"link[@name='link{i}']/collision") is not None
        for flag in ['gravity', 'selfCollide']:
            key = f"gazebo[@reference='link{i}']/{flag}"
            assert robot.findtext(key).lower() == 'true'
            assert default.findtext(key).lower() == 'false'


def test_official_mesh_integrity_and_link_registration():
    robot = model()
    source = json.loads((PKG / 'meshes/rml63/realman-source.json').read_text())
    assert source['variant'] == {'base_type': 'base_link_III', 'link6_type': 'Link6'}
    for number in range(7):
        ref = 'link'+str(number) if number else 'base_link'
        item, = [f for f in source['files'] if f['path'].endswith('/'+ref+'.STL')]
        assert hashlib.sha256((PKG / 'meshes/rml63' / (ref+'.STL')).read_bytes()).hexdigest() == item['sha256']
    assert robot.find("link[@name='rml63_base_nominal']/visual/geometry/mesh").get('filename').endswith('/rml63/base_link.STL')
    assert robot.find("link[@name='base']/collision[@name='base_pedestal']") is None


def test_base_sits_on_plate_and_shoulder_height_is_measured_from_seat():
    robot = model()
    seat = robot.find("joint[@name='base_to_rml63_nominal']/origin")
    position = np.fromstring(seat.get('xyz'), sep=' ')
    np.testing.assert_allclose(position, [.2205, 0, -.1142], atol=1e-9)
    top = robot.find("link[@name='bz_platform']/visual[@name='bz_support_plate']")
    mount = robot.find("link[@name='rml63_base_nominal']/visual")

    def heights(v):
        path = v.find('geometry/mesh').get('filename').split('robot_description/')[1]
        data = np.fromfile(PKG / path, offset=84, dtype='(3,)<f4,(3,3)<f4,<u2')
        origin = v.find('origin')
        assert all(abs(float(q)) < 1e-10 for q in origin.get('rpy').split()[:2])
        return data['f1'][:, :, 2].astype(float) + float(origin.get('xyz').split()[2])
    assert abs(heights(top).max() - (heights(mount).min()+position[2])) < 1e-7
    z = sum(float(robot.find(f"joint[@name='joint{i}']/origin").get('xyz').split()[2])
            for i in (1, 2))
    assert abs(z-.1625) < 1e-8


def test_unverified_preview_never_creates_the_production_tcp(tmp_path):
    standard = model()
    assert standard.find("link[@name='abc_tcp_nominal']") is None
    preview = model(show_nominal_abc='true')
    assert preview.find("link[@name='abc_tcp']") is None
    assert preview.find("link[@name='arm_tip_ref']") is None
    joint = preview.find("joint/child[@link='abc_tcp_nominal']/..")
    assert joint is not None
    assert joint.find('parent').get('link') == 'tool0'
    xyz = np.fromstring(joint.find('origin').get('xyz'), sep=' ')
    np.testing.assert_allclose(1000 * xyz, [9.032, -10.492, 275.181])
    assert np.all(np.fromstring(joint.find('origin').get('rpy'), sep=' ') == 0)
    with pytest.raises(xacro.XacroException):
        model(show_nominal_abc='true', use_arm_control='true')

    config = yaml.safe_load((PKG / 'config/assembly_calibration.yaml').read_text())
    config['tool0_to_arm_tip'].update(verified=True, xyz_m=[0.001, 0, 0], rpy_rad=[0, 0, 0])
    filename = tmp_path / 'verified-test.yaml'
    filename.write_text(yaml.safe_dump(config))
    verified = model(show_nominal_abc='true', calibration_file=str(filename))
    assert verified.find("link[@name='abc_tcp_nominal']") is None
    assert verified.find("link[@name='abc_tcp']") is not None
