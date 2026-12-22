"""Offline RML63-B geometry comparison, never a robot driver or calibration.

Usage: python3 tools/diagnostics/rml63_model_check.py path/to/robot_description [path/to/rm_description]
The optional vendor comparison uses the III base and standard Link6 Xacro variant.
Lengths in mm. Angles in rad unless otherwise labelled.
"""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from scipy.spatial.transform import Rotation


# https://develop.realman-robotics.com/robot/robotParameter/RML63OntologyParameters/
RANGES = np.deg2rad([[-178, 178], [-178, 178], [-178, 145],
                     [-178, 178], [-178, 178], [-360, 360]])
NAMES = [f'joint{i}' for i in range(1, 7)]
ZERO = np.zeros(6)
BASE = 'rml63_base_nominal'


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


def read_arm(root, parent):
    """Read the six local transforms. The mounting joint is separate."""
    origins = []
    for i, name in enumerate(NAMES, 1):
        child = f'link{i}'
        joint, = root.findall(f".//joint[@name='{name}']")
        if (joint.get('type') != 'revolute' or joint.find('parent').get('link') != parent
                or joint.find('child').get('link') != child
                or len(root.findall(f".//link[@name='{child}']")) != 1
                or not np.array_equal(xyz(joint.find('axis').get('xyz')), [0, 0, 1])):
            raise ValueError(f'Expected {name} from {parent} to {child} about local +Z')
        origins.append(from_origin(joint.find('origin')))
        parent = child
    return np.array(origins)


def rz(q):
    return pose(Rotation.from_rotvec([0, 0, q]).as_matrix())


def fk(arm, q):
    m = np.eye(4)
    poses = []
    for origin, angle in zip(arm, q):
        m = m @ origin @ rz(angle)
        poses.append(m)
    return np.array(poses)


def mdh_arm(d1=162.5, d6=115.1):
    # RML63 III-B nominal model. The older II-B reference uses d1=172 mm.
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


def project_arm(source):
    root = ET.parse(source)
    seat, = root.findall(".//joint[@name='base_to_rml63_nominal']")
    if (seat.get('type') != 'fixed' or seat.find('parent').get('link') != 'base'
            or seat.find('child').get('link') != BASE):
        raise ValueError('Invalid arm mounting joint')
    mount = from_origin(seat.find('origin'))
    expected = rz(np.pi)
    expected[:3, 3] = [220.5, 0, -114.2]
    np.testing.assert_allclose(mount, expected, atol=1e-9, rtol=0)
    tool, = root.findall(".//joint/child[@link='tool0']/..")
    if tool.get('type') != 'fixed' or tool.find('parent').get('link') != 'link6':
        raise ValueError('Expected tool0 on the standard link6 flange')
    np.testing.assert_allclose(from_origin(tool.find('origin')), np.eye(4), atol=1e-9, rtol=0)
    arm = read_arm(root, BASE)
    # Check each link frame before accepting its inertia or comparing the TCP.
    np.testing.assert_allclose(arm, mdh_arm(), atol=1e-9, rtol=0)
    return arm, mount


def examine(arm, home, mount):
    reference = mdh_arm()
    lo, hi = RANGES.T
    if home.shape != (6,) or not np.all((lo <= home) & (home <= hi)):
        raise ValueError('HOME outside the nominal III-B angle range')
    samples = [ZERO, home, *np.random.default_rng(889).uniform(lo, hi, (1000, 6))]
    # All six frames use the same q in the URDF and the reference MDH chain.
    actual = np.array([fk(arm, q) for q in samples])
    expected = np.array([fk(reference, q) for q in samples])
    translation = np.linalg.norm(actual[:, :, :3, 3] - expected[:, :, :3, 3], axis=-1)
    relative = actual[:, :, :3, :3].swapaxes(-1, -2) @ expected[:, :, :3, :3]
    angles = Rotation.from_matrix(relative.reshape(-1, 3, 3)).magnitude()
    errors = np.stack([translation, np.rad2deg(angles).reshape(translation.shape)], axis=-1)
    if not np.all(errors <= 1e-7):
        raise ValueError('A link frame disagrees with the III-B nominal chain')
    return {'joint_names': NAMES,
            'mount_xyz_mm': mount[:3, 3].tolist(),
            'shoulder_height_mm': float((mount @ actual[0, 1])[2, 3]),
            'HOME_deg': np.rad2deg(home).tolist(),
            'sample_count': len(samples),
            'residual_zero_mm_deg': errors[0, -1].tolist(),
            'residual_HOME_mm_deg': errors[1, -1].tolist(),
            'residual_max_mm_deg': errors[:, -1].max(axis=0).tolist(),
            'all_links_max_mm_deg': errors.max(axis=(0, 1)).tolist()}


def sample_check(package, arm):
    sample = json.loads((package / 'test/data/rml63_iii_b.json').read_text())['pendant']
    if sample['work'] != 'Base' or sample['tool'] != 'Abc':
        raise ValueError('Expected a Base + Abc pendant sample')
    tool = yaml.safe_load((package / 'config/assembly_calibration.yaml').read_text())['arm_tip_to_abc']
    abc = pose(Rotation.from_euler('xyz', tool['rpy_rad']).as_matrix(),
               1000 * np.array(tool['xyz_m']))
    target = pose(Rotation.from_euler('xyz', sample['rpy_rad']).as_matrix(), sample['xyz_mm'])
    q = np.deg2rad(sample['joint_deg'])
    if q.shape != (6,):
        raise ValueError('Expected six pendant angles')
    predictions = {
        'II_B': fk(mdh_arm(d1=172), q)[-1] @ abc,
        'III_B': fk(mdh_arm(), q)[-1] @ abc,
        'G_Robot': fk(arm, q)[-1] @ abc,
    }
    return {name: {'xyz_mm': frame[:3, 3].tolist(), 'error_mm_deg': list(compare(frame, target))}
            for name, frame in predictions.items()}


def vendor_check(package, arm):
    """Check the local III-B vendor model without requiring ROS for the main audit."""
    import xacro
    options = {'base_type': 'base_link_III', 'link6_type': 'Link6'}
    model = xacro.process_file(str(package / 'urdf/rml_63.urdf.xacro'), mappings=options)
    root = ET.fromstring(model.toxml())
    vendor = read_arm(root, 'base_link')
    errors = np.array([compare(a, b) for a, b in zip(arm, vendor)])
    # RealMan writes pi/2 and pi to four decimals in the Xacro origins.
    if not np.all(errors <= [1e-7, 0.001]):
        raise ValueError('Unexpected difference in III-B vendor joint origins')
    return {**options, 'local_origin_max_mm_deg': errors.max(axis=0).tolist()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package', type=Path)
    parser.add_argument('reference', type=Path, nargs='?', help='Optional RealMan rm_description')
    args = parser.parse_args()
    config = yaml.safe_load((args.package / 'config/arm_home.yaml').read_text())
    params = config['arm_home_publisher']['ros__parameters']
    if params['joint_names'] != NAMES:
        raise ValueError('Expected HOME in joint1 through joint6 order')
    arm, mount = project_arm(args.package / 'urdf/components/arm.xacro')
    nominal = examine(arm, np.array(params['positions']), mount)
    sample = sample_check(args.package, arm)
    if not np.all(np.array(sample['G_Robot']['error_mm_deg']) <= [0.03, 0.06]):
        raise ValueError('Base + Abc disagrees with the recorded pendant sample')
    output = {
        'scope': 'Offline kinematic consistency only. No physical calibration or motion validation.',
        'assumptions': ['III-B base seated on BZ-00 plate at -114.2 mm, yaw pi, no spacer',
                        'Identity tool0 to Arm_Tip for comparison only'],
        'URDF_d4_d6_mm': lengths(arm),
        'RML63-III-B_MDH': nominal,
        'pendant_Base_Abc': sample,
    }
    if args.reference:
        output['vendor_xacro'] = vendor_check(args.reference, arm)
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
