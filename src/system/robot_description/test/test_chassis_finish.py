"""Protect the BZ-00 visual split and the shared arm/chassis finish."""
from collections import Counter
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np


PKG = Path(__file__).resolve().parents[1]
PARTS = ET.parse(PKG / 'urdf/components/base.xacro').find(".//link[@name='base']")
FACET = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])


def facets(path):
    raw = path.read_bytes()
    count, = struct.unpack_from('<I', raw, 80)
    assert len(raw) == 84 + FACET.itemsize * count
    return np.frombuffer(raw, dtype=FACET, offset=84)


def test_split_preserves_original_chassis_and_marks_only_the_outer_panels():
    expected = Counter(f.tobytes() for f in facets(PKG / 'meshes/base.STL'))
    # The rear-left outer ear exists only in the original BZ-00 STEP assembly.
    ear = 'bz_rear_left_handle_bracket'
    expected.update(f.tobytes() for f in facets(PKG / f'meshes/chassis/{ear}.STL'))
    actual = Counter()
    marks = Counter()
    materials = {}
    for visual in PARTS.findall('visual'):
        name = visual.get('name')
        materials[name] = visual.find('material').get('name')
        for key in ('xyz', 'rpy'):
            assert visual.find('origin').get(key) == '0 0 0'
        uri = visual.find('geometry/mesh').get('filename')
        assert uri == f'package://robot_description/meshes/chassis/{name}.STL'
        data = facets(PKG / 'meshes/chassis' / f'{name}.STL')
        for facet in data:
            key = facet.tobytes()
            if key in expected:
                actual[key] += 1
                continue
            # Only the vector logo and side stripes may add triangles.
            x, y, z = facet['vertices'].T
            side = np.sign(y[0])
            np.testing.assert_allclose(y, side * .2913, atol=1e-7)
            assert max(abs(x)) < .29 and min(z) > -.12 and max(z) < -.04
            assert facet['normal'][1] * side > .99
            marks[side] += 1
    assert actual == expected
    assert marks == {-1: 28, 1: 28}
    assert materials['base_shell'] == 'arm_shell'
    assert materials['base_housing'] == 'arm_housing'
    assert materials['base_trim'] == 'arm_trim'
    assert materials[ear] == 'chassis_alloy'


def test_each_grip_has_both_end_brackets():
    """At either end of each 160 mm grip the ear must wrap around its axle."""
    def vertices(material):
        paths = [PKG / v.find('geometry/mesh').get('filename').removeprefix(
            'package://robot_description/') for v in PARTS.findall('visual')
            if v.find('material').get('name') == material]
        return 1000 * np.vstack([facets(path)['vertices'].reshape(-1, 3) for path in paths])

    grips = vertices('arm_trim')
    metal = vertices('chassis_alloy')
    for side in (-1, 1):
        for center in (-237, 227):
            grip = grips[(side * grips[:, 1] > 310) & (abs(grips[:, 0] - center) < 85)]
            np.testing.assert_allclose([grip[:, 0].min(), grip[:, 0].max()],
                                       [center - 80, center + 80], atol=.05)
            for end in (center - 75.5, center + 75.5):
                ear = metal[(side * metal[:, 1] > 310) & (abs(metal[:, 0] - end) < 8)]
                assert len(ear), f'Missing handle bracket at X={end} mm, side={side}'
                np.testing.assert_allclose([ear[:, 0].min(), ear[:, 0].max()],
                                           [end - 7.5, end + 7.5], atol=.05)
                assert ear[:, 2].max() > 51 and (side * ear[:, 1]).max() > 332
