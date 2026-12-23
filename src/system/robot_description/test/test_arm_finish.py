"""Verify the graphite-white visuals against the six original RealMan meshes."""

import math
from pathlib import Path
import struct
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
MESHES = ROOT / 'meshes/rml63'
ARM = ET.parse(ROOT / 'urdf/components/arm.xacro').getroot()[0]
MATERIALS = ET.parse(ROOT / 'urdf/common/materials.xacro')
PALETTE = {
    'arm_shell': 'edf3f7',
    'arm_housing': '354961',
    'arm_trim': 'ff852e',
    'arm_flange': 'acbfd1',
    'arm_seal': '162334',
}


def triangles(path):
    data = path.read_bytes()
    n, = struct.unpack_from('<I', data, 80)
    assert n and len(data) == 84 + 50 * n, path
    for row in struct.iter_unpack('<12fH', data[84:]):
        yield row[3:6], row[6:9], row[9:12]


def mesh_path(visual):
    mesh = visual.find('geometry/mesh')
    assert tuple(map(float, mesh.get('scale', '1 1 1').split())) == (1, 1, 1)
    uri = mesh.get('filename')
    prefix = 'package://robot_description/'
    assert uri.startswith(prefix)
    return ROOT / uri[len(prefix):]


def area(triangle):
    a, b, c = triangle
    u, v, w = (x - y for x, y in zip(b, a))
    i, j, k = (x - y for x, y in zip(c, a))
    return math.hypot(v * k - w * j, w * i - u * k, u * j - v * i) / 2


def vertices(faces):
    return {p for face in faces for p in face}


class ArmFinish(unittest.TestCase):
    def test_palette_applied_to_all_six_links(self):
        for name, hex_rgb in PALETTE.items():
            color = MATERIALS.find(f"material[@name='{name}']/color")
            self.assertIsNotNone(color, name)
            rgba = tuple(round(255 * float(v)) for v in color.get('rgba').split())
            self.assertEqual(rgba, (*bytes.fromhex(hex_rgb), 255))
        for i in range(1, 7):
            visuals = ARM.findall(f"link[@name='link{i}']/visual")
            expected = {'arm_trim', 'arm_seal'}
            expected.add('arm_flange' if i == 6 else 'arm_housing')
            if i in (2, 4, 5):
                expected.add('arm_shell')
            self.assertSetEqual({v.find('material').get('name') for v in visuals}, expected, i)

    def test_split_preserves_official_surfaces_in_their_link_frames(self):
        for i in range(1, 7):
            visuals = ARM.findall(f"link[@name='link{i}']/visual")
            original = list(triangles(MESHES / f'link{i}.STL'))
            parts = [t for v in visuals for t in triangles(mesh_path(v))]
            self.assertGreater(len(visuals), 1, i)
            for visual in visuals:
                finish = visual.find('material').get('name').removeprefix('arm_')
                self.assertEqual(mesh_path(visual), MESHES / f'link{i}_{finish}.STL')
                origin = visual.find('origin')
                for attr in ('xyz', 'rpy'):
                    self.assertEqual(tuple(map(float, origin.get(attr).split())), (0, 0, 0), i)
            self.assertTrue(vertices(original).issubset(vertices(parts)), i)
            self.assertTrue(math.isclose(math.fsum(map(area, original)),
                                         math.fsum(map(area, parts)), rel_tol=1e-6), i)

    def test_orange_flange_band_uses_link_coordinates(self):
        flange = ARM.find("link[@name='link6']")
        band = [v for v in flange.findall('visual')
                if v.find('material').get('name') == 'arm_trim']
        self.assertEqual(len(band), 1)
        # The MDH link frame coincides with the source mesh. Evaluate the
        # cut in float32 mm, at the same precision as the finish generator.
        def local_z(vertex):
            return struct.unpack('<f', struct.pack('<f', 1000 * vertex[2]))[0]

        z_mm = list(map(local_z, vertices(triangles(mesh_path(band[0])))))
        self.assertAlmostEqual(min(z_mm), -24, delta=0.001)
        self.assertAlmostEqual(max(z_mm), -21.5, delta=0.001)
        for visual in flange.findall('visual'):
            for face in triangles(mesh_path(visual)):
                centre = sum(map(local_z, face)) / 3
                if -24 <= centre < -21.5:
                    self.assertEqual(visual.find('material').get('name'), 'arm_trim')
                if -21.5 <= centre <= -2:
                    self.assertEqual(visual.find('material').get('name'), 'arm_flange')

    def test_long_white_link_has_no_axial_stripe(self):
        # Official III-B link2.STL uses MDH X along the shaft. A radial finish
        # rule applied across the entire length would turn half the shaft orange.
        for vis in ARM.findall("link[@name='link2']/visual"):
            if vis.find('material').get('name') != 'arm_shell':
                for face in triangles(mesh_path(vis)):
                    assert all(not 0.055 < p[0] < 0.325 for p in face)


if __name__ == '__main__':
    unittest.main()
