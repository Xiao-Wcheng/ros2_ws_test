"""Test the optional collision primitives in link space, independent of joint pose."""
from math import cos, sin
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np

PACKAGE = Path(__file__).resolve().parents[1]
COMPONENTS = PACKAGE / 'urdf' / 'components'
NAMESPACE = '{http://www.ros.org/wiki/xacro}'
FAMILIES = {
    'binding_gun': ['binding_gun_link'],
    'base': ['base', 'lun1', 'lun2', 'lun3', 'lun4'],
    'binding_mechanism': ['DG1', 'qigang', 'travel_flag_right'] + [
        f'actuator_{side}_{end}_{part}' for side in ('left', 'right')
        for end in ('front', 'rear') for part in ('body', 'rod')],
    'chassis_equipment': ['bz_platform', 'bz_pm_t45_positive_x_link',
                          'bz_pm_t45_center_link', 'bz_pm_t45_negative_x_link',
                          'bz_cx441_negative_y_link', 'bz_cx441_inner_positive_y_link',
                          'bz_cx441_outer_positive_y_link'],
    'arm': ['rml63_base_nominal', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6'],
    'wrist_camera': ['d435i_mount_link', 'd435i_body_link'],
}
# These points sit in empty space between the two runners, above the
# arm mount and on either side of the J2-to-J3 link, in metres.
CLEAR = {
    'base': [(0.2, 0, 0.1), (0.1, 0.12, -0.27)],
    'DG1': [(0.27, -0.1, -0.165)],
    'qigang': [(0.135, 0.24, 0.16)],
    'link2': [(0.1751248653, -0.1346524473, -0.081), (0.1346524473, 0.1751248653, -0.081)],
    'link4': [(-0.0004080234, 0.0299972252, -0.02349)],
}
STL = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])


def vector(node, key, fallback='0 0 0'):
    return np.array(node.get(key, fallback).split(), dtype=float)


def pose(node):
    origin = node.find('origin')
    if origin is None:
        return np.eye(3), np.zeros(3)
    r, p, y = vector(origin, 'rpy')
    rx = np.array([[1, 0, 0], [0, cos(r), -sin(r)], [0, sin(r), cos(r)]])
    ry = np.array([[cos(p), 0, sin(p)], [0, 1, 0], [-sin(p), 0, cos(p)]])
    rz = np.array([[cos(y), -sin(y), 0], [sin(y), cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx, vector(origin, 'xyz')


def triangles(visual):
    mesh = visual.find('geometry/mesh')
    path = PACKAGE / mesh.attrib['filename'].split('package://robot_description/')[1]
    raw = np.fromfile(path, offset=84, dtype=STL)['vertices']
    rotation, translation = pose(visual)
    return (raw * vector(mesh, 'scale', '1 1 1')) @ rotation.T + translation


def inside(points, body):
    rotation, translation = pose(body)
    local = (points - translation) @ rotation
    geom = body.find('geometry')[0]
    tolerance = 1e-7
    if geom.tag == 'box':
        half = vector(geom, 'size') / 2
        assert np.all(half > 0)
        return (np.abs(local) <= half + tolerance).all(axis=-1)
    if geom.tag == 'cylinder':
        radius = float(geom.attrib['radius'])
        half = float(geom.attrib['length']) / 2
        assert radius > 0 and half > 0
        return ((np.abs(local[..., 2]) <= half + tolerance) &
                (np.linalg.norm(local[..., :2], axis=-1) <= radius + tolerance))
    raise AssertionError(f'Unsupported primitive {geom.tag}')


class TestCoverage(unittest.TestCase):
    def test_solid_covers_each_visual_triangle(self):
        # A box or cylinder is convex. If one encloses all three corners
        # of a face it also covers the interior, including mesh seams.
        for source, names in FAMILIES.items():
            macro = ET.parse(COMPONENTS / (source + '.xacro')).find(NAMESPACE + 'macro')
            for name in names:
                with self.subTest(link=name):
                    link = macro.find(f"link[@name='{name}']")
                    bodies = link.findall(
                        NAMESPACE + "if[@value='${use_robot_collision}']/collision"
                    )
                    self.assertTrue(bodies)
                    self.assertEqual(len(bodies), len(link.findall('.//collision')))
                    visuals = link.findall('visual')
                    self.assertTrue(visuals)
                    for visual in visuals:
                        faces = triangles(visual)
                        self.assertGreater(len(faces), 0)
                        for body in bodies:
                            faces = faces[~inside(faces, body).all(axis=1)]
                            if not len(faces):
                                break
                        self.assertEqual(len(faces), 0, f'{name}: uncovered triangles')
                    if name in CLEAR:
                        for body in bodies:
                            self.assertFalse(inside(np.array(CLEAR[name]), body).any())


if __name__ == '__main__':
    unittest.main()
