"""Compare the expanded robot to the published RML63 III-B model without fitting it."""

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import xacro
import yaml

PKG = Path(__file__).resolve().parents[1]
DATA = json.loads((PKG / 'test/data/rml63_iii_b.json').read_text())
CALIBRATION = PKG / 'config/assembly_calibration.yaml'


def transform(xyz, rpy):
    cr, cp, cy = np.cos(rpy)
    sr, sp, sy = np.sin(rpy)
    x, y, z = xyz
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr, x],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr, y],
                     [-sp, cp*sr, cp*cr, z], [0, 0, 0, 1]])


def origins():
    xml = xacro.process_file(str(PKG / 'urdf/robot.urdf.xacro'), mappings={
        'controllers_file': str(PKG / 'config/arm_controllers.yaml'),
        'calibration_file': str(CALIBRATION),
    })
    robot = ET.fromstring(xml.toxml())
    parent = 'rml63_base_nominal'
    chain = []
    for i in range(1, 7):
        joint = robot.find(f"joint[@name='joint{i}']")
        assert joint.find('parent').get('link') == parent
        assert joint.find('axis').get('xyz') == '0 0 1'
        parent = joint.find('child').get('link')
        assert parent == f'link{i}'
        origin = joint.find('origin')
        chain.append(transform(1000 * np.fromstring(origin.get('xyz'), sep=' '),
                               np.fromstring(origin.get('rpy'), sep=' ')))
    return chain


def flange(chain, angles):
    frame = np.eye(4)
    for joint, angle in zip(chain, angles):
        frame = frame @ joint @ transform([0, 0, 0], [0, 0, angle])
    return frame


def mdh(angles):
    # RealMan RML63 III-B, mm. Independent closed-form modified DH matrices.
    rows = [(0, 0, 162.5, 0), (-86, -90, 0, -90), (380, 0, 0, 90),
            (69, 90, 405, 0), (0, -90, 0, 180), (0, -90, 115.1, 180)]
    frame = np.eye(4)
    for q, (a, alpha, d, zero) in zip(angles, rows):
        ca, sa = np.cos(np.deg2rad(alpha)), np.sin(np.deg2rad(alpha))
        theta = q + np.deg2rad(zero)
        c, s = np.cos(theta), np.sin(theta)
        frame = frame @ np.array([[c, -s, 0, a], [s*ca, c*ca, -sa, -d*sa],
                                  [s*sa, c*sa, ca, d*ca], [0, 0, 0, 1]])
    return frame


def test_controller_angles_match_mdh_without_conversion():
    chain = origins()
    home = yaml.safe_load((PKG / 'config/arm_home.yaml').read_text())
    home = home['arm_home_publisher']['ros__parameters']['positions']
    rng = np.random.default_rng(63)
    for q in [np.zeros(6), home, *rng.uniform(-0.75, 0.75, (64, 6))]:
        np.testing.assert_allclose(flange(chain, q), mdh(q),
                                   rtol=0, atol=1e-8)


def test_pendant_base_abc_sample_without_enabling_real_calibration():
    sample = DATA['pendant']
    assert (sample['work'], sample['tool']) == ('Base', 'Abc')
    q = np.deg2rad(sample['joint_deg'])
    tool = yaml.safe_load(CALIBRATION.read_text())['arm_tip_to_abc']
    abc = flange(origins(), q) @ transform(1000 * np.array(tool['xyz_m']), tool['rpy_rad'])
    expected = transform(sample['xyz_mm'], sample['rpy_rad'])
    # Error relative to rounded pendant values, not a physical accuracy guarantee.
    assert np.linalg.norm(abc[:3, 3] - expected[:3, 3]) < 0.03
    relative = abc[:3, :3].T @ expected[:3, :3]
    assert np.arccos(np.clip((relative.trace() - 1) / 2, -1, 1)) < 0.001


def test_each_visual_uses_the_manufacturer_output_frame():
    # At controller zero the seven vendor STLs use the following successive
    # MDH frames. This catches a shifted or inverted mesh even if FK still passes.
    robot = ET.fromstring(xacro.process_file(str(PKG / 'urdf/robot.urdf.xacro'), mappings={
        'controllers_file': str(PKG / 'config/arm_controllers.yaml'),
        'calibration_file': str(CALIBRATION),
    }).toxml())
    base = robot.find("link[@name='rml63_base_nominal']/visual/origin")
    assert all(float(x) == 0 for k in ('xyz', 'rpy') for x in base.get(k).split())
    chain = origins()
    pose = np.eye(4)
    for i in range(6):
        pose = pose @ chain[i]
        expected = mdh(np.zeros(i + 1))
        visuals = robot.findall(f"link[@name='link{i+1}']/visual/origin")
        assert visuals
        for visual in visuals:
            xyz = 1000 * np.fromstring(visual.get('xyz'), sep=' ')
            rpy = np.fromstring(visual.get('rpy'), sep=' ')
            np.testing.assert_allclose(pose @ transform(xyz, rpy), expected, rtol=0, atol=1e-8)
