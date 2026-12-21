"""Verify the graphite-white visuals against the original six CAD meshes."""

import math
from pathlib import Path
import struct
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
ARM = ET.parse(ROOT / 'urdf/components/arm.xacro').getroot()[0]
MATERIALS = ET.parse(ROOT / 'urdf/common/materials.xacro')
PALETTE = {
    'arm_shell': 'f5f3ec',
    'arm_housing': '495363',
    'arm_trim': 'ffa63c',
    'arm_flange': 'c4cbd4',
    'arm_seal': '233348',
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
            visuals = ARM.findall(f"link[@name='RB{i}']/visual")
            expected = {'arm_trim', 'arm_seal'}
            expected.add('arm_flange' if i == 6 else 'arm_housing')
            if i in (2, 4, 5):
                expected.add('arm_shell')
            self.assertSetEqual({v.find('material').get('name') for v in visuals}, expected, i)

    def test_split_preserves_cad_surface_and_visual_origins(self):
        for i in range(1, 7):
            visuals = ARM.findall(f"link[@name='RB{i}']/visual")
            original = list(triangles(ROOT / 'meshes' / f'RB{i}.STL'))
            parts = [t for v in visuals for t in triangles(mesh_path(v))]
            self.assertGreater(len(visuals), 1, i)
            self.assertTrue(all(v.find('origin').attrib == visuals[0].find('origin').attrib
                                for v in visuals), i)
            self.assertTrue(vertices(original).issubset(vertices(parts)), i)
            self.assertTrue(math.isclose(math.fsum(map(area, original)),
                                         math.fsum(map(area, parts)), rel_tol=1e-6), i)

    def test_orange_flange_band_uses_link_coordinates(self):
        flange = ARM.find("link[@name='RB6']")
        band = [v for v in flange.findall('visual')
                if v.find('material').get('name') == 'arm_trim']
        self.assertEqual(len(band), 1)
        origin = band[0].find('origin')
        roll, pitch, _ = map(float, origin.get('rpy').split())
        tz = float(origin.get('xyz').split()[2])
        # The preview encodes positions as float32 twice, in metres and mm.
        # Resolve faces lying on the flange seam with that same precision.
        def float32(value):
            return struct.unpack('<f', struct.pack('<f', value))[0]

        def local_z(vertex):
            x, y, z = vertex
            metres = tz - math.sin(pitch) * x + math.cos(pitch) * (
                math.sin(roll) * y + math.cos(roll) * z)
            return float32(1000 * float32(metres))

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


if __name__ == '__main__':
    unittest.main()
