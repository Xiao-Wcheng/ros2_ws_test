"""Offline RML63-B geometry comparison, never a robot driver or calibration.

Usage: python3 tools/diagnostics/rml63_model_check.py path/to/robot_description path/to/rm_description
The first path must contain the CAD joint chain and its STL visual geometry.
Lengths in mm. Angles in rad unless otherwise labelled.
"""
import argparse
import ast
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import minimize_scalar
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


# https://develop.realman-robotics.com/robot/robotParameter/RML63OntologyParameters/
RANGES = np.deg2rad([[-178, 178], [-178, 178], [-178, 145],
                     [-178, 178], [-178, 178], [-360, 360]])
ZERO = np.zeros(6)


def xyz(s):
    return np.fromstring(s, sep=' ')


def pose(rot=None, p=None):
    t = np.eye(4)
    if rot is not None:
        t[:3, :3] = rot
    if p is not None:
        t[:3, 3] = p
    return t


def from_origin(origin):
    if origin is None:
        return np.eye(4)
    return pose(Rotation.from_euler('xyz', xyz(origin.get('rpy', '0 0 0'))).as_matrix(),
                1000 * xyz(origin.get('xyz', '0 0 0')))


def read_arm(path, pattern):
    model = ET.parse(path)
    joints = []
    for i in range(1, 7):
        joint = model.find(f".//joint[@name='{pattern}{i}']")
        assert np.array_equal(xyz(joint.find('axis').get('xyz')), [0, 0, 1])
        joints.append(from_origin(joint.find('origin')))
    return np.array(joints)


def rz(q):
    return pose(Rotation.from_rotvec([0, 0, q]).as_matrix())


def fk(arm, q, base=np.eye(4)):
    m = base.copy()
    poses = []
    for origin, angle in zip(arm, q):
        m = m @ origin @ rz(angle)
        poses.append(m)
    return np.array(poses)


def mdh_arm(d1=172, d6=115.1):
    # d1 follows the supplied RML63 II reference. RML63 III uses 162.5.
    rows = [(0, 0, d1, 0), (-86, -90, 0, -90), (380, 0, 0, 90),
            (69, 90, 405, 0), (0, -90, 0, 180), (0, -90, d6, 180)]
    out = []
    for a, alpha, d, offset in rows:
        base = pose(Rotation.from_rotvec([np.deg2rad(alpha), 0, 0]).as_matrix(), [a, 0, 0])
        out.append(base @ rz(np.deg2rad(offset)) @ pose(p=[0, 0, d]))
    return np.array(out)


def compare(a, b):
    error = Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude()
    return np.linalg.norm(a[:3, 3] - b[:3, 3]), np.rad2deg(error)


def radius(poses):
    return np.linalg.norm(np.cross(poses[-1, :3, 3] - poses[0, :3, 3], poses[0, :3, 2]))


def common(poses, i):
    """Nearest points on two consecutive axes. Origins along shafts need not match."""
    p, q = poses[i:i + 2, :3, 3]
    x, y = poses[i:i + 2, :3, 2]
    if np.linalg.norm(np.cross(x, y)) < 1e-5:
        return p, q - ((q - p) @ x) * x
    u, v = np.linalg.lstsq(np.array([x, -y]).T, q - p, rcond=None)[0]
    return p + x * u, q + y * v


def lengths(arm):
    poses = fk(arm, ZERO)
    d4 = np.linalg.norm(common(poses, 2)[1] - common(poses, 3)[0])
    d6 = np.linalg.norm(common(poses, 4)[1] - poses[-1, :3, 3])
    return [d4, d6]


def feature(poses, i, sign5=1):
    if i < 3:
        p, q = common(poses, i)
        return q - p
    if i == 3:
        return poses[4, :3, 2] * sign5  # two branches in spherical wrist
    if i == 4:
        return poses[5, :3, 2]  # outward axis
    return poses[5, :3, 0]  # flange roll convention, not controller roll


def pivot_angle(a, b, n):
    a = a - (a @ n) * n
    b = b - (b @ n) * n
    return np.arctan2(np.cross(a, b) @ n, a @ b)


def solve(cad, ref, sign5):
    a = fk(cad, ZERO)
    b = fk(ref, ZERO)
    mount = rz(np.pi)  # fixed mounting shell orientation inferred via mesh fit
    mount[:3, 3] = common(a, 0)[0] - mount[:3, :3] @ common(b, 0)[0]
    offsets = ZERO.copy()
    signs = np.ones(6)
    for i in range(6):
        b = fk(ref, offsets, mount)
        z = b[i, :3, 2]
        signs[i] = np.sign(z @ a[i, :3, 2])
        offsets[i] = pivot_angle(feature(b, i), feature(a, i, sign5), z)
    return mount, signs, offsets


def mesh(package, model, n):
    vertices = []
    for vis in ET.parse(package / model).findall(f".//link[@name='{n}']/visual"):
        t = from_origin(vis.find('origin'))
        path = package / vis.find('geometry/mesh').get('filename').split('/', 3)[-1]
        data = np.fromfile(path, offset=84, dtype='(3,)f4,(3,3)f4,u2')['f1']
        vertices.append(data.astype(float).reshape(-1, 3) * 1000 @ t[:3, :3].T + t[:3, 3])
    return np.unique(np.vstack(vertices), axis=0)


def best_yaw(target, source):
    # Brute-force around the entire vertical axis, then refine using a clipped NN objective.
    tree = cKDTree(target)
    def score(deg):
        pts = source @ rz(np.deg2rad(deg))[:3, :3].T
        return np.minimum(tree.query(pts)[0], 5).mean()
    center = min(range(0, 360, 2), key=score)
    res = minimize_scalar(score, method='bounded', bounds=(center - 2, center + 2))
    return float(res.x)


def register(cad_path, ref_path, cad, ref):
    def visual(i):
        n = f'RB{i}' if i else 'base'
        name = 'arm' if i else 'base'
        cad_pts = mesh(cad_path, f'urdf/components/{name}.xacro', n)
        ref_pts = mesh(ref_path, 'urdf/rml_63.urdf', f'link{i}' if i else 'base_link')
        return cad_pts, ref_pts

    base, fixed = visual(0)
    mount, _, _ = solve(cad, ref, 1)
    base = base - mount[:3, 3]
    base = base[np.linalg.norm(base[:, :2], axis=1) < 66]
    wrist, flange = visual(6)
    cad4, ref4 = visual(4)
    branches = []
    for sign5 in [1, -1]:
        t, _, delta = solve(cad, ref, sign5)
        tr = np.linalg.inv(fk(cad, ZERO)[3]) @ fk(ref, delta, t)[3]
        pts = ref4 @ tr[:3, :3].T + tr[:3, 3]
        branches.append(np.median(cKDTree(cad4).query(pts)[0]))
    return {'shell_yaw_deg': best_yaw(base, fixed), 'flange_yaw_deg': best_yaw(wrist, flange),
            'RB4_nearest_vertex_median_mm_plus_minus': branches}


def examine(cad, ref, home):
    mount, signs, offsets = solve(cad, ref, 1)
    cad_limits = np.sort((RANGES - offsets[:, None]) * signs[:, None], axis=1)
    lo, hi = cad_limits.T
    assert np.all((lo <= home) & (home <= hi))
    assert np.allclose(signs, [1, -1, -1, 1, 1, 1])
    assert np.allclose(fk(cad, ZERO)[0, :3, 2], [0, 0, 1])
    # The two original zero poses disagree. The remapped flange radius should agree.
    raw = [radius(fk(cad, ZERO)), radius(fk(ref, ZERO))]
    assert abs(raw[0] - raw[1]) > 500
    assert abs(raw[0] - radius(fk(ref, offsets))) < 2
    # Deterministic offline samples only. No joint commands or connection to hardware.
    samples = [ZERO, home, *np.random.default_rng(889).uniform(lo, hi, (1000, 6))]
    err = np.array([compare(fk(cad, q)[-1], fk(ref, signs * q + offsets, mount)[-1])
                    for q in samples])
    assert (err.max(axis=0) < [2, .001]).all()
    return {'raw_radii_mm': raw, 'd4_d6_reference_mm': lengths(ref),
            'reference_base_translation_mm': mount[:3, 3].tolist(),
            'sign': signs.tolist(), 'offset_rad': offsets.tolist(),
            'reference_HOME_deg': np.rad2deg(home * signs + offsets).tolist(),
            'CAD_limits_principal_branch_rad': cad_limits.tolist(),
            'sample_count': len(samples),
            'residual_zero_mm_deg': err[0].tolist(),
            'residual_HOME_mm_deg': err[1].tolist(),
            'residual_max_mm_deg': err.max(axis=0).tolist()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cad', type=Path)
    parser.add_argument('reference', type=Path)
    args = parser.parse_args()
    home = np.array(ast.literal_eval(re.search(
        r'positions:\s*(\[.*?\])', (args.cad / 'config/arm_home.yaml').read_text())[1]))
    cad = read_arm(args.cad / 'urdf/components/arm.xacro', 'J-RB')
    ref = read_arm(args.reference / 'urdf/rml_63.urdf', 'joint')
    registration = register(args.cad, args.reference, cad, ref)
    assert abs(registration['shell_yaw_deg'] - 180) < 1
    assert abs(registration['flange_yaw_deg']) < 1
    same, flipped = registration['RB4_nearest_vertex_median_mm_plus_minus']
    assert same < 10 < flipped
    output = {'scope': 'Offline model comparison only. Not actual joint zeros or motion limits.',
              'assumptions': ['J1 mount yaw 180 degrees', 'CAD and reference flange X aligned',
                              'J6 winding ambiguous', 'RML63 II nominal d1 and standard B flange'],
              'mesh_registration': registration, 'CAD_d4_d6_mm': lengths(cad),
              'rml_63.urdf': examine(cad, ref, home),
              'RML63-B_MDH': examine(cad, mdh_arm(), home)}
    print(json.dumps(output, indent=2))


if __name__ == '__main__':
    main()
