"""Guard the original mounting and the rigid CAD assembly on the sixth axis."""

from math import cos, dist, sin
from pathlib import Path
import struct
import xml.etree.ElementTree as ET


PACKAGE = Path(__file__).resolve().parents[1]
URDF = PACKAGE / 'urdf'


def macro(name):
    return ET.parse(URDF / 'components' / name).getroot().find(
        '{http://www.ros.org/wiki/xacro}macro'
    )


def coords(node, key):
    return tuple(float(n) for n in node.get(key).split())


def transform(origin, point):
    """Apply the URDF fixed-axis roll, pitch and yaw, then translation."""
    a, b, c = coords(origin, 'rpy')
    x, y, z = point
    y, z = cos(a) * y - sin(a) * z, sin(a) * y + cos(a) * z
    x, z = cos(b) * x + sin(b) * z, -sin(b) * x + cos(b) * z
    x, y = cos(c) * x - sin(c) * y, sin(c) * x + cos(c) * y
    return tuple(p + t for p, t in zip((x, y, z), coords(origin, 'xyz')))


def joint(parent, name):
    return parent.find(f"joint[@name='{name}']")


def test_first_axis_on_original_bore_with_iii_b_base_seated_on_plate():
    arm = macro('arm.xacro')
    mount = joint(arm, 'base_to_rml63_nominal')
    assert mount.get('type') == 'fixed'
    assert mount.find('parent').get('link') == 'base'
    assert mount.find('child').get('link') == 'rml63_base_nominal'
    base = mount.find('origin')
    assert coords(base, 'xyz') == (0.2205, 0, -0.1142)
    assert dist(transform(base, (1, 0, 0)), (-0.7795, 0, -0.1142)) < 1e-12
    first = joint(arm, 'joint1')
    assert first.find('parent').get('link') == 'rml63_base_nominal'
    axis = first.find('origin')

    def chassis(point):
        return transform(base, transform(axis, point))

    assert dist(chassis((0, 0, 0)), (0.2205, 0, 0.0483)) < 1e-12
    second = joint(arm, 'joint2').find('origin')
    assert dist(chassis(coords(second, 'xyz')), (0.3065, 0, 0.0483)) < 1e-12


def test_wrist_visual_and_tool_flange():
    arm = macro('arm.xacro')
    j6 = joint(arm, 'joint6')
    assert j6.get('type') == 'revolute'
    assert coords(j6.find('axis'), 'xyz') == (0, 0, 1)
    limit = ET.parse(URDF / 'robot.urdf').find("joint[@name='joint6']/limit")
    assert float(limit.get('lower')) < 0 < float(limit.get('upper'))
    face = j6.find('origin')
    centre = coords(face, 'xyz')
    assert abs(dist(centre[:2], (0, 0)) - 0.1151) < 1e-12
    assert abs(centre[2]) < 1e-12
    outward = tuple(x - y for x, y in zip(transform(face, (0, 0, 1)), centre))
    assert dist(outward, (0, 1, 0)) < 1e-6
    visual = arm.find("link[@name='link6']/visual/origin")
    tool = joint(arm, 'link6_to_tool0').find('origin')
    # The official B mesh and tool0 share the same flange origin.
    for p in ((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)):
        assert dist(transform(visual, p), p) < 1e-12
        assert dist(transform(tool, p), p) < 1e-9


def test_static_models_match_wrist_and_fixed_camera_branches():
    arm, camera = macro('arm.xacro'), macro('wrist_camera.xacro')
    gun = macro('binding_gun.xacro')
    static = [ET.parse(URDF / name).getroot()
              for name in ('robot.urdf', 'robot_full_abs.urdf')]
    for src, name, parent, child in (
        (arm, 'joint6', 'link5', 'link6'),
        (arm, 'link6_to_tool0', 'link6', 'tool0'),
        (gun, 'mount_to_binding_gun', 'd435i_mount_link', 'binding_gun_link'),
        (gun, 'binding_gun_to_tip', 'binding_gun_link', 'binding_tip_link'),
        (gun, 'binding_gun_to_jaw_center', 'binding_tip_link', 'binding_jaw_center_link'),
        (camera, 'tool0_to_d435i_mount', 'tool0', 'd435i_mount_link'),
        (camera, 'd435i_mount_to_body', 'd435i_mount_link', 'd435i_body_link'),
    ):
        for model in (src, *static):
            item = joint(model, name)
            assert item.find('parent').get('link') == parent
            assert item.find('child').get('link') == child
            assert item.get('type') == ('revolute' if name == 'joint6' else 'fixed')
            if child != 'binding_tip_link':
                assert item.find('origin').attrib == joint(src, name).find('origin').attrib
    body = joint(camera, 'd435i_mount_to_body').find('origin')
    assert dist(coords(body, 'xyz'), (0.000242, 0.135982, 0.019612)) < 1e-6
    assert dist(transform(body, (0.1, 0, 0)), (0.000260, 0.135982, 0.119612)) < 1e-6


def test_split_mesh_and_camera_assets_exist_in_metres():
    for name, count in (('rml63/link5', 4704), ('rml63/link6', 3410), ('D435i', None), ('D435i_mount', None)):
        data = (PACKAGE / 'meshes' / (name + '.STL')).read_bytes()
        triangles = struct.unpack_from('<I', data, 80)[0]
        assert triangles > 0 and len(data) == 84 + 50 * triangles
        if count is not None:
            assert triangles == count
        max_coord = max(abs(x) for tri in struct.iter_unpack('<12fH', data[84:])
                        for x in tri[3:12])
        assert 0.02 < max_coord < 0.2


def test_mod880_tip_and_plate_clearance():
    import numpy as np
    gun = macro('binding_gun.xacro')
    mount = joint(gun, 'mount_to_binding_gun').find('origin')
    main = ET.parse(URDF / 'robot.urdf.xacro')
    arg = main.find("{http://www.ros.org/wiki/xacro}arg[@name='binding_tip_xyz']")
    tip = coords(arg, 'default')
    assert dist(transform(mount, tip), (-0.002761883, 0.011131398, 0.302832371)) < 1e-8
    points = []
    for mesh in gun.findall("link[@name='binding_gun_link']/visual/geometry/mesh"):
        path = PACKAGE / mesh.get('filename').split('package://robot_description/')[1]
        raw = np.fromfile(path, offset=84, dtype='(3,)<f4,(3,3)<f4,<u2')
        assert path.stat().st_size == 84 + 50*len(raw)
        points.append(raw['f1'].reshape(-1, 3))
    vertices = np.vstack(points)
    np.testing.assert_allclose(np.ptp(vertices, axis=0), [0.275, 0.051, 0.087], atol=1e-5)
    assert abs(tip[0] - vertices[:, 0].min()) < 1e-7
    # Project onto the normal of the mounting plate (camera housing +X).
    body = joint(macro('wrist_camera.xacro'), 'd435i_mount_to_body').find('origin')
    axis = np.array(transform(body, (1, 0, 0))) - coords(body, 'xyz')
    normal = np.array(transform(mount, (-1, 0, 0))) - coords(mount, 'xyz')
    np.testing.assert_allclose(normal, axis, atol=1e-8)
    clearance = np.dot(coords(mount, 'xyz'), axis) - vertices[:, 0].max() - 0.007831879
    assert abs(clearance - 0.020) < 1e-7


def test_bracket_seats_on_official_flange_and_carries_both_accessories():
    import numpy as np

    robot = ET.parse(URDF / 'robot.urdf')
    def vertices(path):
        mesh = np.fromfile(PACKAGE / 'meshes' / path, offset=84, dtype='(3,)<f4,(3,3)<f4,<u2')
        return np.unique(mesh['f1'].reshape(-1, 3), axis=0)

    flange = vertices('rml63/link6.STL')
    plate = vertices('D435i_mount.STL')
    mount = joint(robot, 'tool0_to_d435i_mount')
    assert mount.find('parent').get('link') == 'tool0'
    assert mount.get('type') == 'fixed'
    for child in ['d435i_body_link', 'binding_gun_link']:
        item = robot.find(f"joint/child[@link='{child}']/..")
        assert item.find('parent').get('link') == 'd435i_mount_link'
        assert item.get('type') == 'fixed'
    # Fit against all the seating-plane vertices, not just the bracket origin.
    face = plate[plate[:, 2] < 0]
    assert len(face) >= 300
    z = np.array([transform(mount.find('origin'), v)[2] for v in face])
    assert abs(flange[:, 2].max()) < 1e-6
    assert np.max(abs(z - flange[:, 2].max())) < 1e-6
