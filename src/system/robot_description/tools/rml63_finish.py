"""Rebuild the graphite-white STL parts in the official RealMan link frames."""

from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
MESHES = ROOT / 'meshes/rml63'
STL = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])

# The original finish was drawn in these local cutting frames. Transform the
# cutting planes only. Vertices stay in the RealMan link frame and no robot
# joint, installation transform or URDF origin enters the color definition.
# The precision of (Z shift in metres, roll, yaw in radians) matters at seams.
CUT_FRAMES = {
    1: (0.0485874, 0, 3.09039999999979),
    2: (-0.0509999999999999, 3.14159265358979, 2.3954487898289),
    3: (-0.0494999999999999, 3.14159265358979, 0.824611019609),
    4: (0.32349, 0, 1.5571951281689),
    5: (0.0499989999999999, 0, -3.124928128234),
    6: (0, 0, 0),
}

# Each decision is (cutting axis, offset in mm, lower side, upper side).
X, Z = (1, 0, 0), (0, 0, 1)
SHOULDER = (.05117, .99869, 0)
UPPER = (-.73433, .67879, 0)
ELBOW = (1, -.01358, 0)
WRIST = (.01666, -.99986, 0)


def bands(axis, first, *pairs):
    """(threshold, next finish) in ascending order."""
    if not pairs:
        return first
    threshold, after = pairs[0]
    return axis, threshold, first, bands(axis, after, *pairs[1:])


RULES = {
    1: bands(Z, 'seal', (-4, 'trim'), (1, 'seal'), (9, (
        X, 43, 'housing', bands(SHOULDER, 'housing', (41, 'trim'), (45, 'seal'))))),
    # On the III-B arm the shoulder seam intersects the long tube.
    # Confine that seam to the proximal joint, outside the shaft bands.
    2: bands(UPPER, bands(Z, 'seal', (4.3, 'trim'), (8.3, 'housing')),
             (42, 'seal'), (46, 'trim'), (51, 'shell'),
             (329, 'trim'), (334, 'seal'), (338, 'housing')),
    3: (Z, -4.4, (UPPER, 76, (Z, -8.3, (UPPER, 71.3, 'housing', 'trim'),
                               'trim'), 'seal'), 'seal'),
    4: bands(Z, 'seal', (8, 'trim'), (12.8, 'housing'), (42.7, 'seal'),
             (46.2, 'trim'), (50.6, 'shell'), (270, (
                 ELBOW, 54, 'seal',
                 bands(Z, 'shell', (280, 'trim'), (284.2, 'seal'), (287.8, 'housing'))))),
    5: bands(WRIST, bands(Z, 'seal', (6, 'trim'), (10, 'housing')),
             (41.545, 'shell'), (72.745, 'trim'), (76.545, 'seal')),
    6: bands(Z, 'seal', (-24, 'trim'), (-21.5, 'flange'), (-2, 'seal')),
}


def planes(branch):
    if isinstance(branch, tuple):
        n, k, low, high = branch
        yield n, k
        yield from planes(low)
        yield from planes(high)


def color(branch, point):
    while isinstance(branch, tuple):
        n, k, low, high = branch
        branch = low if np.dot(n, point) < k else high
    return branch


def split(poly, distances):
    halves = ([], [])
    a, previous = poly[-1], distances[-1]
    for b, current in zip(poly, distances):
        if previous * current < 0:
            cut = (previous * b - current * a) / (previous - current)
            halves[0].append(cut)
            halves[1].append(cut)
        if current <= 0:
            halves[0].append(b)
        if current >= 0:
            halves[1].append(b)
        a, previous = b, current
    return [np.array(half) for half in halves]


def partition(faces, rot, offset, rules):
    # Split both sides of every shared edge at the same points, including
    # planes that only change the finish on one side of a previous cut.
    polygons = list(faces)
    for n, k in planes(rules):
        axis = 1000 * (rot.T @ n)
        threshold = k - np.dot(offset, n)
        parts = []
        for poly in polygons:
            d = poly @ axis - threshold
            if d.min() < 0 < d.max():
                parts.extend(split(poly, d))
            else:
                parts.append(poly)
        polygons = parts
    # Close to planar seams the STL float32 round trip can move a fragment
    # across a threshold. Match the viewer's float32 metres -> float32 mm.
    triangles = np.array([(p[0], a, b) for p in polygons
                          for a, b in zip(p[1:], p[2:])], dtype='<f4')
    metres = (triangles.astype(float) @ rot.T + offset / 1000).astype('<f4')
    centres = (metres * 1000).mean(axis=1, dtype=float)
    groups = defaultdict(list)
    for face, point in zip(triangles, centres):
        groups[color(rules, point)].append(face)
    return groups


def surfaces(faces):
    return np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])


def write_stl(path, triangles):
    vertices = np.array(triangles, dtype='<f4')
    normals = surfaces(vertices.astype(float))
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 0
    records = np.zeros(int(valid.sum()), dtype=STL)
    records['vertices'] = vertices[valid]
    records['normal'] = normals[valid] / lengths[valid, None]
    assert len(records)
    with path.open('wb') as stream:
        stream.write(b'Derived from RealMan RML63III-B. Graphite white split by G-Robot, metres.'.ljust(80, b' '))
        stream.write(len(records).to_bytes(4, 'little'))
        records.tofile(stream)
    return records['vertices'].astype(float)


def generate_arm():
    for i, rules in RULES.items():
        name = f'link{i}'
        z, roll, yaw = CUT_FRAMES[i]
        rot = Rotation.from_euler('xyz', [roll, 0, yaw]).as_matrix()
        offset = np.array([0, 0, 1000 * z])
        original = np.fromfile(MESHES / f'{name}.STL', dtype=STL,
                               offset=84)['vertices'].astype(float)
        groups = partition(original, rot, offset, rules)
        total = 0
        for key, triangles in sorted(groups.items()):
            out = write_stl(MESHES / f'{name}_{key}.STL', triangles)
            total += np.linalg.norm(surfaces(out), axis=1).sum() / 2
        area = np.linalg.norm(surfaces(original), axis=1).sum() / 2
        print(name, len(groups), 'materials, relative area difference', abs(total / area - 1))
        assert abs(total / area - 1) < 1e-6


if __name__ == '__main__':
    generate_arm()
