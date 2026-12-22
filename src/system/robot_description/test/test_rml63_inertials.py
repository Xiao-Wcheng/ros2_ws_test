"""Validate the six moving links against RealMan RML63III-B design data."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro

PKG = Path(__file__).resolve().parents[1]
MASSES = [1.598, 2.990, 1.357, 1.864, 1.023, 0.107]

# Independent reference for the moving arm alone, about the nominal MDH Base.
# For each official link table, sum the homogeneous second moments T P T^T,
# P = [[tr(L)/2 I - L, m c], [m c^T, m]] in the specified MDH pose.
# https://develop.realman-robotics.com/robot/robotParameter/RML63OntologyParameters/
SAMPLES = [
    (np.zeros(6),
     [-0.04764036715516, -0.03345545530820, 0.47108751459895],
     [[2.79977059180360, -0.02171744285500, 0.16792066362020],
      [-0.02171744285500, 2.81318913483160, 0.13104451195900],
      [0.16792066362020, 0.13104451195900, 0.05801106902800]]),
    (np.deg2rad([2.507, -18.104, -80.454, 0.155, -86.393, 1.969]),
     [-0.22969457128110, -0.04355800647207, 0.37496719042173],
     [[1.58673515844682, -0.09986082743532, 1.00302859018060],
      [-0.09986082743532, 2.37746740016689, 0.15413195620126],
      [1.00302859018060, 0.15413195620126, 0.84975488735470]]),
]


def origin(node, joint_angle=0.):
    roll, pitch, yaw = np.fromstring(node.get('rpy', '0 0 0'), sep=' ')
    matrix = np.eye(4)
    matrix[:3, 3] = np.fromstring(node.get('xyz'), sep=' ')
    for angle, i, j in [(yaw, 0, 1), (pitch, 2, 0), (roll, 1, 2), (joint_angle, 0, 1)]:
        rotation = np.eye(4)
        rotation[i, i] = rotation[j, j] = np.cos(angle)
        rotation[j, i], rotation[i, j] = np.sin(angle), -np.sin(angle)
        matrix = matrix @ rotation
    return matrix


@pytest.mark.parametrize('angles, centre, tensor', SAMPLES, ids=['zero_mdh', 'pendant'])
def test_link_inertials_in_arm_base(angles, centre, tensor):
    model = xacro.process_file(str(PKG / 'urdf/robot.urdf.xacro'), mappings={
        'calibration_file': str(PKG / 'config/assembly_calibration.yaml'),
        'controllers_file': str(PKG / 'config/arm_controllers.yaml'),
    })
    robot = ET.fromstring(model.toxml())
    frame = np.eye(4)
    first_moment = np.zeros(3)
    inertia = np.zeros((3, 3))
    for i, (q, expected_mass) in enumerate(zip(angles, MASSES), 1):
        frame = frame @ origin(robot.find(f"joint[@name='joint{i}']/origin"), q)
        link = robot.find(f"link[@name='link{i}']")
        assert len(link.findall('inertial')) == 1
        mass = float(link.find('inertial/mass').get('value'))
        assert mass == expected_mass
        com = frame @ origin(link.find('inertial/origin'))
        rotation, point = com[:3, :3], com[:3, 3]
        attrs = link.find('inertial/inertia')
        local = np.array([[float(attrs.get('i' + min(a, b) + max(a, b))) for b in 'xyz']
                          for a in 'xyz'])
        x, y, z = np.linalg.eigvalsh(local)
        assert 0 < x and x + y > z
        first_moment += mass * point
        inertia += rotation @ local @ rotation.T
        inertia += mass * (np.eye(3) * (point @ point) - np.outer(point, point))
    np.testing.assert_allclose(first_moment / sum(MASSES), centre, atol=1e-10, rtol=0)
    np.testing.assert_allclose(inertia, tensor, atol=1e-10, rtol=0)


def test_fixed_arm_seat_does_not_double_count_chassis_inertia():
    """Recombine the stationary housings in the original chassis frame."""
    root = ET.parse(PKG / 'urdf/robot.urdf')
    seat = origin(root.find("joint[@name='base_to_rml63_nominal']/origin"))
    expected_com = np.array([-0.101814441609565, -0.0147465765968584, -0.038934403231032])
    expected_tensor = np.array([
        [0.0596363586455178, 6.4449189666695e-5, -8.92383955831356e-5],
        [6.4449189666695e-5, 0.152485620365332, 0.0015880136931959],
        [-8.92383955831356e-5, 0.0015880136931959, 0.187825520354914]])
    mass, moment, total = 0.0, np.zeros(3), np.zeros((3, 3))
    for name, frame in [('base', np.eye(4)), ('rml63_base_nominal', seat)]:
        part = root.find(f"link[@name='{name}']/inertial")
        m = float(part.find('mass').get('value'))
        com = frame @ origin(part.find('origin'))
        rotation, point = com[:3, :3], com[:3, 3]
        attrs = part.find('inertia')
        tensor = np.array([[float(attrs.get('i' + min(a, b) + max(a, b))) for b in 'xyz']
                           for a in 'xyz'])
        small, medium, large = np.linalg.eigvalsh(tensor)
        assert 0 < small and large < small + medium and m > 0
        mass += m
        moment += m * point
        delta = point - expected_com
        total += rotation @ tensor @ rotation.T + m * (np.eye(3)*(delta @ delta) - np.outer(delta, delta))
    np.testing.assert_allclose(mass, 16.5233376778751, rtol=0, atol=1e-12)
    np.testing.assert_allclose(moment / mass, expected_com, rtol=0, atol=1e-12)
    np.testing.assert_allclose(total, expected_tensor, rtol=0, atol=1e-12)
