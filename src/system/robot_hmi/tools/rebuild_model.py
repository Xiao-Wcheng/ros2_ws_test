"""Build the offline Studio preview from URDF visuals. No ROS runtime is required."""
import base64
import json
import struct
import xml.etree.ElementTree as ET
from collections import defaultdict
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
PKG = HERE.parent.parent / 'robot_description'
robot = ET.parse(PKG / 'urdf/robot.urdf').getroot()
materials = {m.get('name'): m.find('color') for m in robot.findall('material')}
joints = {j.find('child').get('link'): j for j in robot.findall('joint')}
groups = {f'link{i}': i for i in range(1, 7)}
groups['base'] = 0
chassis = ['lun1', 'lun2', 'lun3', 'lun4', 'DG1', 'qigang']
groups.update({name: i for i, name in enumerate(chassis, 7)})


def vec(s):
    return np.fromstring(s, sep=' ')


def transform(node):
    origin = node.find('origin')
    t = np.eye(4)
    if origin is not None:
        t[:3, :3] = Rotation.from_euler('xyz', vec(origin.get('rpy', '0 0 0'))).as_matrix()
        t[:3, 3] = vec(origin.get('xyz', '0 0 0'))
    return t


@lru_cache(None)
def frame(link):
    if link in groups:
        return groups[link], np.eye(4)
    joint = joints[link]
    group, t = frame(joint.find('parent').get('link'))
    return group, t @ transform(joint)


def triangles(g):
    if g.tag == 'mesh':
        path = PKG / g.get('filename').removeprefix('package://robot_description/')
        buf = path.read_bytes()
        n, = struct.unpack_from('<I', buf, 80)
        assert len(buf) == 84 + n * 50, path
        xyz = np.ndarray((n, 3, 3), '<f4', buf, 96, (50, 12, 4)).astype(float)
        return xyz * vec(g.get('scale', '1 1 1'))
    if g.tag == 'cylinder':
        angles = np.arange(32) * np.pi / 16
        xy = np.stack([np.cos(angles), np.sin(angles)], axis=1) * float(g.get('radius'))
        h = float(g.get('length')) / 2
    elif g.tag == 'box':
        a, b, h = vec(g.get('size')) / 2
        xy = np.array([[a, b], [-a, b], [-a, -b], [a, -b]])
    else:
        raise ValueError(g.tag)
    n = len(xy)
    upper = np.column_stack([xy, np.full(n, h)])
    xyz = np.vstack([upper, upper * [1, 1, -1], [0, 0, h], [0, 0, -h]])
    i = np.arange(n)
    j = (i + 1) % n
    return xyz[np.vstack([np.c_[i, j, i*0 + 2*n], np.c_[n+j, n+i, i*0 + 2*n + 1],
                          np.c_[i, i+n, j+n], np.c_[i, j+n, j]])]


def color(v):
    material = v.find('material')
    c = material.find('color')
    if c is None:
        c = materials[material.get('name')]
    rgb = vec(c.get('rgba'))[:3]
    return '#%02x%02x%02x' % tuple(np.rint(rgb * 255).astype(int))


def normals(tris):
    return np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])


def pack(v, f):
    used, remap = np.unique(f.ravel(), return_inverse=True)
    return v[used], remap.reshape(-1, 3)


def clean(v, f, colors):
    keep = np.any(normals(v[f]) != 0, axis=1)
    f, colors = f[keep], colors[keep]
    ids = np.sort(f, axis=1) @ np.array([1, len(v), len(v)**2])
    idx = np.unique(ids, return_index=True)[1]
    v, f = pack(v, f[idx])
    return v, f, colors[idx]


def simplify(tris, source, budget, cell):
    # 0.1 mm quantization. Pre-cluster dense details, keeping an original
    # vertex in each cell. Weld shared vertices within this visual.
    p = np.rint(tris.reshape(-1, 3) * 10000)
    assert np.isfinite(p).all() and abs(p).max() < 32767
    keys = np.rint(p / cell).astype('int64') @ np.array([1, 65536, 4294967296])
    _, idx, inv = np.unique(keys, return_index=True, return_inverse=True)
    extrema = np.r_[p.argmin(0), p.argmax(0)]
    idx[inv[extrema]] = extrema
    v, f, source = clean(p[idx], inv.reshape(-1, 3), source)
    if len(f) <= budget:
        return v, f, source
    # Accumulate plane quadrics, then collapse independent short edges
    # toward the endpoint with the lower accumulated surface error.
    n = normals(v[f])
    area = np.linalg.norm(n, axis=1)
    n /= area[:, None]
    planes = np.c_[n, -np.sum(n * v[f[:, 0]], axis=1)]
    q = planes[:, :, None] * planes[:, None, :] * np.sqrt(area)[:, None, None]
    Q = np.zeros((len(v), 4, 4))
    for col in f.T:
        np.add.at(Q, col, q)
    H = np.c_[v, np.ones(len(v))]
    fixed = np.zeros(len(v), dtype=bool)
    fixed[np.r_[v.argmin(0), v.argmax(0)]] = True
    rejected = np.empty(0, dtype=np.int64)
    for _ in range(90):
        if len(f) <= budget:
            break
        # Every edge is a candidate. Filter by cost at both endpoints.
        a, b = f.ravel(), f[:, [1, 2, 0]].ravel()
        ab = np.einsum('ni,nij,nj->n', H[a], Q[b], H[a])
        ba = np.einsum('ni,nij,nj->n', H[b], Q[a], H[b])
        ab[fixed[b]], ba[fixed[a]] = np.inf, np.inf
        cost = np.minimum(ab, ba) + .03 * np.sum((v[a] - v[b])**2, axis=1)
        choose = ab <= ba
        dst, src = np.where(choose, a, b), np.where(choose, b, a)
        edge = np.minimum(a, b) * len(v) + np.maximum(a, b)
        if len(rejected):
            cost[np.isin(edge, rejected)] = np.inf
        best = np.full(len(v), np.inf)
        np.minimum.at(best, a, cost)
        np.minimum.at(best, b, cost)
        cand = np.flatnonzero(np.isfinite(cost) & (cost == best[a]) & (cost == best[b]))
        cand = cand[np.argsort(cost[cand], kind="stable")]
        seen, ids = set(), []
        for i in cand:
            if src[i] in seen or dst[i] in seen:
                continue
            ids.append(i)
            seen.update((src[i], dst[i]))
            if 2 * len(ids) >= len(f) - budget:
                break
        if not ids:
            break
        x, y = src[ids], dst[ids]
        mapping = np.arange(len(v))
        mapping[x] = y
        new = mapping[f]
        valid = np.all(new != new[:, [1, 2, 0]], axis=1)
        # Reject edge collapses that flip surviving triangles.
        flipped = valid & (np.sum(normals(v[f]) * normals(v[new]), axis=1) <= 0)
        if flipped.any():
            reject = np.isin(x, f[flipped])
            rejected = np.union1d(rejected, edge[ids][reject])
            mapping[x[reject]] = x[reject]
            x, y = x[~reject], y[~reject]
            new = mapping[f]
            valid = np.all(new != new[:, [1, 2, 0]], axis=1)
        if not len(x):
            continue
        Q[y] += Q[x]
        f, source = new[valid], source[valid]
    return clean(v, f, source)


def settings(name):
    """Triangle budget and pre-clustering pitch in 0.1 mm units for each link."""
    # The chassis contains low-poly disconnected boxes that can disappear in
    # a global edge collapse. Keep these, the six links and the camera bracket.
    if name.startswith('link') or name in ('base', 'd435i_mount_link'):
        return float('inf'), 1
    if name.startswith('lun'):
        return 1250, 4
    if name.startswith('actuator'):
        return 1100, 3
    if name.startswith('bz_') and name != 'bz_platform':
        return 240, 3
    return {'bz_platform': (11600, 8), 'DG1': (8000, 3),
            'qigang': (11000, 2), 'rml63_base_nominal': (4800, 1),
            'd435i_body_link': (9600, 1), 'binding_gun_link': (26000, 2)}.get(name, (400, 1))


def visual_budgets(name, meshes):
    # Simplify each URDF visual separately. Otherwise the highly tessellated
    # wire spool consumes much of the gun's budget and thin inserts disappear.
    budget, cell = settings(name)
    counts = np.array([len(tris) for tris in meshes])
    if sum(counts) <= budget:
        return [(len(tris), 1) for tris in meshes]
    # Weight surface area most strongly and retain a smaller allowance for
    # complex profiles. The square root leaves detail on small hardware.
    area = np.array([np.linalg.norm(normals(tris), axis=1).sum() for tris in meshes])
    weights = np.sqrt(area) * counts**0.15
    limits = np.ceil(budget * weights / weights.sum()).astype(int)
    return [(limit, cell if count > 3 * limit else 1) for limit, count in zip(limits, counts)]


def encode(array, dtype):
    return base64.b64encode(array.astype(dtype).tobytes()).decode('ascii')


@lru_cache(None)
def roller(name):
    # The front and rear short rollers have the same symmetric V profile.
    vis = robot.find(f"./link[@name='{name}']/visual")
    xyz = triangles(vis.find('geometry')[0]).reshape(-1, 3) * 1000
    radii = np.linalg.norm(xyz[:, :2], axis=1)
    radius = round(float(radii.max()), 2)
    z = xyz[:, 2]
    z0, z1 = round(float(z.min()), 2), round(float(z.max()), 2)
    mid = (z0 + z1) / 2
    if name in ('lun2', 'lun4'):
        return [(z0+1, radius), (z1-1, radius)]
    root = round(float(radii[np.abs(z-mid) < .01].max()), 2)
    upper = z[np.abs(radii-radius) < .01]
    span = round(float(np.min(np.abs(upper-mid))), 2)
    assert 0 < root < radius and 0 < span < (z1-z0)/2
    return [(z0+1, radius), (mid-span, radius), (mid, root),
            (mid+span, radius), (z1-1, radius)]


def witness_marks():
    # Thin paint stripes make rotation legible on plain, axisymmetric rollers.
    # A separate batch keeps them out of feedback views and raw sensor frames.
    for name in chassis[:4]:
        profile = roller(name)
        for i in range(4):
            angles = np.linspace(-.105, .105, 5) + i * np.pi / 2
            verts = [[(r + .18)*np.cos(a), (r + .18)*np.sin(a), z]
                     for z, r in profile for a in angles]
            faces = []
            for j in range(len(profile)-1):
                for k in range(5*j, 5*j+4):
                    faces.extend([[k, k+1, k+5], [k+5, k+1, k+6]])
            yield [groups[name], '#ff902f' if i == 2 else '#adc4d4',
                   encode(np.rint(np.array(verts) * 10), '<i2'), encode(np.array(faces), '<u2'), 'guide']


def slab_geometry():
    world = PKG.parents[1] / 'simulation/rebar_gazebo/worlds/rebar_field.world'
    grid = ET.parse(world).find(".//model[@name='rebar_grid']/link")
    rod = grid.find("visual[@name='rebar_x_000']/geometry/cylinder")
    length = float(rod.findtext('length'))
    pitch = vec(grid.findtext("visual[@name='rebar_x_001']/pose"))[1]
    diameter = round(float(rod.findtext('radius'))*2000)
    bottom = vec(grid.findtext("visual[@name='rebar_x_000']/pose"))[2]
    clearance = round(float(bottom*1000 - diameter/2), 6)
    # A round longitudinal bar touches both flanks. Its centre is one
    # normal radius below the flanks, not one radius below the outer lip.
    guides = []
    for name in ('lun1', 'lun3'):
        (_, _), (edge, rim), (mid, root), *_ = roller(name)
        slope = (rim-root)/(mid-edge)
        normal = np.hypot(1, slope)
        centre = transform(joints[name]) @ [0, 0, mid/1000, 1]
        x = centre[0]*1000
        z = centre[2]*1000-root-diameter/2*(1+normal)
        contact = root+diameter/2*slope*slope/normal
        guides.append([x, z, contact])
    if not np.allclose(*guides, atol=.01, rtol=0):
        raise ValueError('The two guide wheels do not share a longitudinal bar')
    x, z, contact = guides[0]
    return dict(length=round(length*1000), diameter=diameter, clearance=clearance, pitch=round(pitch*1000),
                guideX=round(float(x), 3), z=round(float(z), 6), contact=round(float(contact), 6))


def main():
    batches = defaultdict(list)
    for link in robot.findall('link'):
        name = link.get('name')
        visuals = link.findall('visual')
        if not visuals:
            continue
        group, t = frame(name)
        meshes = []
        for vis in visuals:
            m = t @ transform(vis)
            xyz = triangles(vis.find('geometry')[0])
            meshes.append(xyz @ m[:3, :3].T + m[:3, 3])
        total = 0
        for vis, tris, limits in zip(visuals, meshes, visual_budgets(name, meshes)):
            v, f, source = simplify(tris, np.arange(len(tris)), *limits)
            # Recover original STL winding on thin faces distorted by quantization.
            original = normals(tris[source])
            reverse = np.sum(normals(v[f]) * original, axis=1) < 0
            f[reverse] = f[reverse, ::-1]
            assert len(f) and np.all(np.sum(normals(v[f]) * original, axis=1) >= 0)
            batches[group, color(vis)].append((v, f))
            total += len(f)
        print(name, total, flush=True)
    out = []
    for (group, shade), parts in sorted(batches.items()):
        v = np.vstack([p for p, _ in parts])
        f = np.vstack([faces + i for (_, faces), i in zip(parts, np.cumsum([0]+[len(p) for p, _ in parts]))])
        assert f.max() < len(v) < 65536 and f.min() >= 0
        assert np.all(np.any(normals(v[f]) != 0, axis=1))
        out.append([group, shade, encode(v, '<i2'), encode(f, '<u2')])
    out.extend(witness_marks())
    data = json.dumps(out, separators=(',', ':'))
    count = sum(len(f) for parts in batches.values() for _, f in parts)
    print('Triangles', count, 'bytes', len(data), 'entries', len(out))
    write_model(data)


def write_model(data):
    def mm(t):
        a = t.copy()
        a[:3, 3] *= 1000
        return a

    def flat(m):
        return m.round(12).ravel().tolist()

    frames, limits = [], []
    for i in range(1, 7):
        joint = joints[f'link{i}']
        assert joint.get('name') == f'joint{i}'
        assert np.array_equal(vec(joint.find('axis').get('xyz')), [0, 0, 1])
        frames.append(mm(transform(joint)))
        lim = joint.find('limit')
        limits.append([float(lim.get(key)) for key in ('lower', 'upper')])
    group, mount = frame(joints['link1'].find('parent').get('link'))
    assert group == 0
    frames[0] = mm(mount) @ frames[0]
    group, tip = frame('binding_jaw_center_link')
    assert group == 6
    jaw = mm(tip)
    config = (PKG / 'config/arm_home.yaml').read_text()
    home = np.fromstring(config.split('positions: [')[1].split(']')[0], sep=',')
    assert home.size == 6
    hand = np.eye(4)
    for f, angle in zip(frames, home):
        r = np.eye(4)
        r[:3, :3] = Rotation.from_euler('z', angle).as_matrix()
        hand = hand @ f @ r
    tcp = hand @ jaw
    yaw = np.arctan2(tcp[1, 0], tcp[0, 0])
    vertical = Rotation.from_euler('z', yaw).as_matrix() @ np.diag([1, -1, -1])
    joints_mm = []
    for i, name in enumerate(chassis):
        j = joints[name]
        assert j.find('parent').get('link') == ('DG1' if name == 'qigang' else 'base')
        assert j.get('type') == ('continuous' if i < 4 else 'prismatic')
        assert np.array_equal(vec(j.find('axis').get('xyz')), [0, 0, 1])
        joints_mm.append(flat(mm(transform(j))))
    group, camera = frame('d435i_body_link')
    assert group == 6
    housing = robot.find("./link[@name='d435i_body_link']/collision/geometry/box")
    face = np.eye(4)
    face[0, 3] = vec(housing.get('size'))[0]/2
    slab = slab_geometry()
    radii = [slab['contact'] if i % 2 == 0 else roller(name)[0][1]
             for i, name in enumerate(chassis[:4])]
    model = dict(home=home.tolist(), frames=[flat(f) for f in frames], mount=flat(mm(mount)),
                 limits=limits, jaw=flat(jaw), ori=flat(vertical),
                 chassis=joints_mm, radii=radii, camera=flat(mm(camera @ face)), slab=slab)
    js = 'const studioK=' + json.dumps(model, separators=(',', ':')) + ';\n'
    (HERE.parent / 'resources/model.js').write_text(js + 'const studioMeshes=' + data + ';\n')


if __name__ == '__main__':
    main()
