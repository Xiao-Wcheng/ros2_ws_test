"""BZ-00 kinematic and geometry checks, entirely offline."""
from itertools import product
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro

PKG = Path(__file__).resolve().parents[1]
SOURCE = PKG / 'urdf/robot.urdf.xacro'
SENSORS = ('bz_pm_t45_negative_x_link', 'bz_pm_t45_center_link', 'bz_pm_t45_positive_x_link',
           'bz_cx441_negative_y_link', 'bz_cx441_inner_positive_y_link', 'bz_cx441_outer_positive_y_link')


def model(**kwargs):
    args = dict(controllers_file=str(PKG / 'config/arm_controllers.yaml'),
                calibration_file=str(PKG / 'config/assembly_calibration.yaml'))
    return ET.fromstring(xacro.process_file(str(SOURCE), mappings={**args, **kwargs}).toxml())


def vector(node, key):
    return np.fromstring(node.get(key, '0 0 0'), sep=' ')


def origin(element):
    node = element.find('origin')
    T = np.eye(4)
    if node is None:
        return T
    rpy = vector(node, 'rpy')
    a, b, c = np.cos(rpy)
    x, y, z = np.sin(rpy)
    T[:3, :3] = [[b*c, c*y*x-z*a, c*y*a+z*x], [b*z, z*y*x+c*a, z*y*a-c*x], [-y, b*x, b*a]]
    T[:3, 3] = vector(node, 'xyz')
    return T


def frames(robot, slide=0., lift=0.):
    tree = {j.find('child').get('link'): j for j in robot.findall('joint')}
    poses = {'base': np.eye(4)}
    values = {'J-DG1': slide, 'J-qigang': lift}

    def get(child):
        if child not in poses:
            joint = tree[child]
            t = get(joint.find('parent').get('link')) @ origin(joint)
            if joint.get('type') == 'prismatic':
                t[:3, 3] += values[joint.get('name')] * (t[:3, :3] @ vector(joint.find('axis'), 'xyz'))
            poses[child] = t
        return poses[child]

    for child in tree:
        get(child)
    return poses


def vertices(robot, transforms, link, name):
    visual = robot.find(f"link[@name='{link}']/visual[@name='{name}']")
    file = visual.find('geometry/mesh').get('filename').split('robot_description/')[1]
    mesh = np.fromfile(PKG / file, offset=84, dtype='(3,)<f4,(3,3)<f4,<u2')
    t = transforms[link] @ origin(visual)
    return 1000 * (mesh['f1'].reshape(-1, 3) @ t[:3, :3].T + t[:3, 3])


def test_one_slide_one_lift_four_rods():
    robot = model()
    zero = frames(robot)
    limits = {j.get('name'): tuple(float(j.find('limit').get(k)) for k in ('lower', 'upper'))
              for j in robot.findall("joint[@type='prismatic']")}
    assert limits == {'J-DG1': (-.1, .1), 'J-qigang': (0, .1)}
    for dx, drop in product((-.1, 0, .1), (0, .05, .1)):
        pose = frames(robot, dx, drop)
        for side, end in product(('left', 'right'), ('front', 'rear')):
            name = f'actuator_{side}_{end}'
            body, rod = pose[name+'_body'], pose[name+'_rod']
            np.testing.assert_allclose(body[:3, 3]-zero[name+'_body'][:3, 3], [dx, 0, 0], atol=1e-10)
            np.testing.assert_allclose(rod[:3, 3]-zero[name+'_rod'][:3, 3], [dx, 0, -drop], atol=1e-10)
            np.testing.assert_allclose(body[:3, 2], [0, 0, -1], atol=1e-10)
            tip = np.linalg.inv(body) @ rod
            np.testing.assert_allclose(tip[:3, 3], [0, 0, .02+drop], atol=1e-6)
            np.testing.assert_allclose(tip[:3, :3], np.eye(3), atol=1e-10)
            foot = vertices(robot, pose, 'qigang', 'foot_'+side)
            assert abs(foot[:, 0].mean()-vertices(robot, zero, 'qigang', 'foot_'+side)[:, 0].mean()-1000*dx) < 1e-5
            assert abs(foot[:, 2].min()+280.2+1000*drop) < .01
        for frame in (*SENSORS, 'tool0', 'd435i_body_link', 'binding_tip_link'):
            np.testing.assert_array_equal(pose[frame], zero[frame])
        flag = 'travel_flag_right'
        np.testing.assert_allclose(pose[flag][:3, 3]-zero[flag][:3, 3], [dx, 0, 0], atol=1e-10)


def test_step_and_snapshot_are_fixed_views_only():
    normal = model()
    for params, dx, dz in [({'chassis_pose': 'step'}, .129175, 0),
                           (dict(chassis_pose='snapshot', chassis_slide_mm='-75',
                                 chassis_lift_mm='30'), -.075, .03)]:
        static = model(**params)
        assert not static.findall('ros2_control')
        for n in ('J-DG1','J-qigang'):
            joint = static.find(f"joint[@name='{n}']")
            assert joint.get('type') == 'fixed'
            assert all(joint.find(k) is None for k in ('axis', 'limit', 'dynamics'))
        fixed = frames(static)
        for name, value in frames(normal, dx, dz).items():
            np.testing.assert_allclose(fixed[name], value, atol=1e-12)
        if params['chassis_pose'] == 'step':
            for side in ('left', 'right'):
                carriage = vertices(static, fixed, 'DG1', 'carriage_'+side)
                np.testing.assert_allclose([carriage[:, 0].min(), carriage[:, 0].max()],
                                           [-49.696, 320.304], atol=.01)


@pytest.mark.parametrize('args', [
    dict(chassis_pose='step', use_arm_control='true'),
    dict(chassis_pose='snapshot', use_arm_control='true'),
    dict(chassis_pose='unknown'), dict(chassis_lift_mm='1'),
    dict(chassis_pose='step', chassis_slide_mm='1'),
    dict(chassis_pose='snapshot', chassis_slide_mm='129.175'),
    dict(chassis_pose='snapshot', chassis_slide_mm='-101'),
    dict(chassis_pose='snapshot', chassis_lift_mm='101'),
    dict(chassis_pose='snapshot', chassis_lift_mm='-1'),
    dict(chassis_pose='snapshot', chassis_lift_mm='nan'),
])
def test_invalid_previews_are_rejected(args):
    with pytest.raises(xacro.XacroException):
        model(**args)


def test_sensor_frames_plate_and_roller_geometry():
    robot = model()
    t = frames(robot)
    np.testing.assert_allclose([t[k][:3, 3]*1000 for k in SENSORS],
                               [[-125.6,282,-60.2],[-.6,282,-60.2],[124.4,282,-60.2],
                                [221.5,-52,-275.2],[221.5,17,-275.2],[221.5,52,-275.2]], atol=1e-5)
    for n in SENSORS:
        assert robot.find(f"joint/child[@link='{n}']/..").get('type') == 'fixed'
    plate = vertices(robot, t, 'bz_platform', 'bz_support_plate')
    np.testing.assert_allclose(np.ptp(plate, axis=0), [566,120,10], atol=.001)
    assert abs(plate[:, 2].max()+114.2) < .001
    for i in range(1, 5):
        n = f'lun{i}'
        axle = vertices(robot, t, n, 'bz_'+n+'_shaft')
        assert np.ptp(axle[:, 0]) > 140
        assert robot.find(f"joint[@name='J-{n}']").get('type') == 'continuous'
        np.testing.assert_allclose(t[n][:3, 2], [1,0,0], atol=1e-10)
    active = [e.get('filename').split('/')[-1] for e in robot.iter('mesh')]
    assert not {'DG1.STL','qigang.STL'}.intersection(active)
    for path in (PKG / 'meshes/chassis').glob('*.STL'):
        assert active.count(path.name) == 1


@pytest.mark.parametrize('options', [{}, {'use_arm_control': 'true', 'use_robot_collision': 'true'},
                                     {'chassis_pose': 'step'},
                                     {'arm_physics': 'true', 'use_robot_collision': 'true'}])
def test_gazebo_conversion_preserves_whole_assembly(tmp_path, options):
    # URDF tree checks cannot detect massless intermediate links pruned by libsdformat.
    from collections import Counter
    import shutil
    import subprocess
    if not shutil.which('gz'):
        pytest.skip('Gazebo Classic CLI unavailable')
    robot = model(**options)
    src = tmp_path / 'assembly.urdf'
    ET.ElementTree(robot).write(src, encoding='utf-8', xml_declaration=True)
    result = subprocess.run(['gz', 'sdf', '-p', str(src)], capture_output=True,
                            check=True, timeout=15)
    sdf = ET.fromstring(result.stdout)
    expected = Counter(Path(mesh.get('filename')).name
                       for mesh in robot.findall('link/visual/geometry/mesh'))
    actual = Counter(Path(uri.text).name
                     for uri in sdf.findall('model/link/visual/geometry/mesh/uri'))
    assert actual == expected
    retained = {joint.get('name') for joint in sdf.findall('model/joint')}
    moving = {joint.get('name') for joint in robot.findall('joint')
              if joint.get('type') != 'fixed'}
    assert moving <= retained

    if options.get('arm_physics') == 'true':
        assert sdf.find("model/joint[parent='world']") is not None
        for i in range(1, 7):
            link = sdf.find(f"model/link[@name='link{i}']")
            assert link.findtext('gravity', 'true') in ('1', 'true')
            assert link.findtext('self_collide') in ('1', 'true')
