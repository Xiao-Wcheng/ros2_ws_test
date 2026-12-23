"""Partition the original BZ-00 base into visual STL files. Run only after CAD edits.

The input base.STL remains the source mesh. Preserve every original facet and
its winding. The only extra faces are the G marks on the two flat side covers.
Materials are assigned in base.xacro, with their colours in common/materials.xacro.
"""
from collections import defaultdict
from pathlib import Path
import struct

import numpy as np

MESH = Path(__file__).resolve().parents[1] / 'meshes'
STL = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])
CERAMIC, GRAPHITE, INK = 'shell', 'housing', 'seal'
ALLOY, ORANGE = 'alloy', 'trim'


def base_finish(tris):
    """Assign paint to complete components of the single BZ-00 chassis STL.

    Use the original faces in base coordinates (mm), before simplification.
    No hardcoded STL triangle numbers or dependence on component order.
    """
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    mm = tris * 1000
    points, ids = np.unique(np.round(mm.reshape(-1, 3), 2), axis=0, return_inverse=True)
    edges = ids.reshape(-1, 3)
    graph = coo_matrix((np.ones(edges.size, dtype='uint8'),
                        (edges.ravel(), np.roll(edges, 1, axis=1).ravel())),
                       shape=(len(points), len(points)))
    n, components = connected_components(graph, directed=False)
    lo, hi = np.full((n, 3), np.inf), np.full((n, 3), -np.inf)
    np.minimum.at(lo, components, points)
    np.maximum.at(hi, components, points)
    # Bounds for the component containing each original face.
    face = components[edges[:, 0]]
    left, y_min, z_min = lo[face].T
    right, y_max, z_max = hi[face].T
    span = right - left
    result = np.full(len(tris), GRAPHITE, dtype='<U12')
    result[(z_max < -20) & (span > 300)] = ALLOY
    result[(z_min < -290) & (z_max < -220)] = INK
    result[(z_min < -290) & (z_max > -150)] = 'hub'
    # Top deck, wraparound skirts and the two stacked equipment box sections.
    z_face = mm[:, :, 2]
    result[(z_max >= -.1) & (np.abs(z_face).max(axis=1) < .1)] = CERAMIC
    result[(z_max >= -.1) & (z_min < -140) & (z_face.max(axis=1) < -140)] = INK
    box = (z_max > 137) & (z_max < 139) & (span > 220)
    result[box & (z_face.min(axis=1) > 49.9)] = CERAMIC
    # The display glass and its recessed back have distinct mounting planes.
    panel = mm @ np.array([0., .8660254, .5])
    result[(z_max > 230) & (np.abs(panel - 178.76).max(axis=1) < .1)] = 'glass'
    result[(z_max > 230) & (np.abs(panel - 156.46).max(axis=1) < .1)] = 'back'
    handles = (np.maximum(np.abs(y_min), np.abs(y_max)) > 310) & (z_max > 30)
    result[handles] = ALLOY
    result[handles & (z_min > 30)] = ORANGE
    return result


def side_graphics(batches):
    """Studio's G emblem and two restrained stripes on each solid side panel.

    Render-only decals sit 0.1 mm proud to prevent depth fighting. Coordinates
    are in mm. The markings stay within the original collision boxes.
    """
    for side in (-1, 1):
        def quad(shade, points):
            v = np.array([[-5 - side*x, side*291.3, z] for x, z in points])
            faces = v[[[0, 1, 2], [0, 2, 3]]] / 1000
            if np.cross(faces[0, 1] - faces[0, 0], faces[0, 2] - faces[0, 0])[1] * side < 0:
                faces = faces[:, ::-1]
            batches[shade].extend(faces)

        # Same G outline as the header icon in ui/index.html.
        for a, b, c, d in [
            ((1, 8), (16, 0), (16, 6), (7, 11)),
            ((16, 0), (30, 8), (25, 11), (16, 6)),
            ((1, 8), (7, 11), (7, 23), (1, 26)),
            ((1, 26), (7, 23), (16, 28), (16, 34)),
            ((16, 34), (16, 28), (25, 23), (31, 26)),
            ((25, 20), (31, 20), (31, 26), (25, 23)),
            ((16, 14), (31, 14), (31, 20), (16, 20)),
            ((11, 15), (14, 15), (14, 20), (11, 20)),
        ]:
            quad(CERAMIC, [(2*(u-16), -46-2*v) for u, v in (a, b, c, d)])
        for sign in (-1, 1):
            def stripe(shade, points):
                quad(shade, [(sign*u, v) for u, v in points])
            stripe(ALLOY, [(55, -83), (204, -83), (200, -77), (55, -77)])
            stripe(ORANGE, [(199, -42), (223, -42), (261, -118), (237, -118)])
            stripe(CERAMIC, [(235, -42), (245, -42), (283, -118), (273, -118)])


def main():
    raw = (MESH / 'base.STL').read_bytes()
    count, = struct.unpack_from('<I', raw, 80)
    if len(raw) != 84 + 50 * count:
        raise ValueError('Expected a binary base.STL')
    source = np.frombuffer(raw, dtype=STL, offset=84)
    groups = base_finish(source['vertices'].astype(float))
    if set(groups) != {CERAMIC, GRAPHITE, INK, ALLOY, ORANGE, 'hub', 'glass', 'back'}:
        raise ValueError('Base geometry changed. Recheck the paint regions.')
    decals = defaultdict(list)
    side_graphics(decals)
    for name in sorted(set(groups)):
        part = source[groups == name]
        if name in decals:
            marks = np.zeros(len(decals[name]), dtype=STL)
            p = np.asarray(decals[name])
            marks['vertices'] = p
            n = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
            marks['normal'] = n / np.linalg.norm(n, axis=1)[:, None]
            part = np.concatenate((part, marks))
        path = MESH / 'chassis' / f'base_{name}.STL'
        header = struct.pack('<80sI', b'G-Robot BZ-00 visual', len(part))
        path.write_bytes(header + part.tobytes())


if __name__ == '__main__':
    main()
