#!/usr/bin/env python3
"""Structural tests for the generated 5 m rebar Gazebo world."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import math
import xml.etree.ElementTree as ET
import zlib


PKG_ROOT = Path(__file__).resolve().parents[1]
GENERATOR_PATH = PKG_ROOT / "scripts" / "generate_rebar_grid.py"
SPAWN_LAUNCH = PKG_ROOT / "launch" / "spawn_robot.launch.py"

spec = spec_from_file_location("generate_rebar_grid", GENERATOR_PATH)
generator = module_from_spec(spec)
assert spec.loader is not None
spec.loader.exec_module(generator)


def _world_root():
    return ET.fromstring(generator.build_world_xml())


def _model(root, name):
    found = root.find(f"./world/model[@name='{name}']")
    assert found is not None, f"missing model {name}"
    return found


def _floats(text):
    return tuple(float(value) for value in text.split())


def test_field_and_ground_dimensions_are_5m_and_7m():
    root = _world_root()
    ground = _model(root, "ground_plate")

    assert _floats(ground.findtext("pose"))[:3] == (2.5, 2.5, -0.01)
    ground_size = _floats(
        ground.findtext("./link/collision/geometry/box/size")
    )
    assert ground_size == (7.0, 7.0, 0.02)

    grid = _model(root, "rebar_grid")
    visuals = grid.findall("./link/visual")
    assert len(visuals) == 68
    assert grid.findall("./link/collision") == []

    x_visuals = [item for item in visuals if item.get("name", "").startswith("rebar_x_")]
    y_visuals = [item for item in visuals if item.get("name", "").startswith("rebar_y_")]
    assert len(x_visuals) == 34
    assert len(y_visuals) == 34

    assert math.isclose(_floats(x_visuals[0].findtext("pose"))[1], 0.0)
    assert math.isclose(_floats(x_visuals[-1].findtext("pose"))[1], 4.95)
    assert math.isclose(_floats(y_visuals[0].findtext("pose"))[0], 0.0)
    assert math.isclose(_floats(y_visuals[-1].findtext("pose"))[0], 4.95)

    for bars, height, roll, pitch in (
        (x_visuals, 0.028, 0.0, math.pi/2),
        (y_visuals, 0.034, -math.pi/2, 0.0),
    ):
        for i, bar in enumerate(bars):
            assert float(bar.findtext("geometry/cylinder/length")) == 5.0
            assert float(bar.findtext("geometry/cylinder/radius")) == 0.003
            x, y, z, rx, ry, rz = _floats(bar.findtext("pose"))
            assert math.isclose(y if pitch else x, i * 0.150)
            assert z == height and rz == 0.0
            assert math.isclose(rx, roll) and math.isclose(ry, pitch)


def test_world_has_two_compact_static_lidar_visible_obstacles():
    root = _world_root()
    obstacles = [
        model for model in root.findall("./world/model")
        if model.get("name", "").startswith("static_obstacle_")
    ]
    assert [model.get("name") for model in obstacles] == [
        "static_obstacle_1",
        "static_obstacle_2",
    ]

    for obstacle in obstacles:
        assert obstacle.findtext("static") == "true"
        visual_size = _floats(
            obstacle.findtext("./link/visual/geometry/box/size")
        )
        collision_size = _floats(
            obstacle.findtext("./link/collision/geometry/box/size")
        )
        assert visual_size == collision_size
        assert max(visual_size[:2]) <= 1.0
        assert 0.8 <= visual_size[2] <= 1.2

        pose = _floats(obstacle.findtext("pose"))
        bottom = pose[2] - visual_size[2] / 2.0
        top = pose[2] + visual_size[2] / 2.0
        assert bottom <= 0.0 + 1e-9
        assert top >= 0.60
        assert 0.0 < pose[0] < 5.0
        assert 0.0 < pose[1] < 5.0


def test_nearest_obstacle_does_not_block_robot_spawn_or_short_test_path():
    root = _world_root()
    spawn_x, spawn_y = 0.3785, 0.300

    for index in range(1, 3):
        obstacle = _model(root, f"static_obstacle_{index}")
        pose = _floats(obstacle.findtext("pose"))
        size = _floats(obstacle.findtext("./link/collision/geometry/box/size"))
        clearance = math.hypot(pose[0] - spawn_x, pose[1] - spawn_y) - max(size[:2]) / 2.0
        assert clearance > 1.5

    # Existing short route stays close to x<=0.825 and y<=2.3.
    for index in range(1, 3):
        obstacle = _model(root, f"static_obstacle_{index}")
        pose = _floats(obstacle.findtext("pose"))
        size = _floats(obstacle.findtext("./link/collision/geometry/box/size"))
        x_min = pose[0] - size[0] / 2.0
        y_min = pose[1] - size[1] / 2.0
        assert x_min > 1.5 or y_min > 2.8


def test_both_short_wheel_grooves_straddle_one_upper_bar_at_spawn():
    description = PKG_ROOT.parents[1] / "system/robot_description/urdf/robot.urdf"
    model = ET.parse(description)
    grid = _model(_world_root(), "rebar_grid")
    rail_x, _, rail_z, *_ = _floats(grid.findtext("link/visual[@name='rebar_y_004']/pose"))
    text = SPAWN_LAUNCH.read_text(encoding="utf-8")
    x, y, z, yaw = [float(text.split(f"'-{a}', '")[1].split("'")[0]) for a in 'xyzY']
    assert y == 0.3 and yaw == 0.0
    for name in ("J-lun1", "J-lun3"):
        origin = model.find(f"joint[@name='{name}']/origin")
        wx, wy, wz = _floats(origin.get("xyz"))
        # Axes along +X. Each V groove is 30 mm behind the short wheel origin.
        assert math.isclose(x + wx - 0.030, rail_x, abs_tol=1e-9)
        assert 0 < y + wy < 5
        assert math.isclose((z + wz - 0.025 - rail_z) / math.hypot(1, 5/27),
                            0.003, abs_tol=1e-8)


def test_committed_world_and_sdf_are_generated_from_same_xml():
    expected = generator.build_world_xml()
    world = (PKG_ROOT / "worlds" / "rebar_field.world").read_text(encoding="utf-8")
    sdf = (PKG_ROOT / "worlds" / "rebar_field.sdf").read_text(encoding="utf-8")
    assert world == expected
    assert sdf == expected
    assert (PKG_ROOT / 'worlds/rebar_field.sdf').samefile(PKG_ROOT / 'worlds/rebar_field.world')


def test_shared_rib_texture_is_bundled_and_resolves_in_both_launchers():
    grid = _model(_world_root(), 'rebar_grid')
    for bar in grid.findall('./link/visual'):
        script = bar.find('material/script')
        assert script.findtext('name') == 'GRobot/RibbedSteel'
        scripts, textures = [PKG_ROOT / uri.text.removeprefix('file://') for uri in script.findall('uri')]
    material = (scripts / 'g_robot_rebar.material').read_text(encoding='utf-8')
    assert material == generator.rib_material()
    assert 'texture g_robot_rebar.png' in material
    scale = float(material.split('scale 1 ')[1].split()[0])
    assert math.isclose(5 * scale / generator.TILE_RIBS, .0045)
    png = (textures / 'g_robot_rebar.png').read_bytes()
    assert png[:8] == b'\x89PNG\r\n\x1a\n'
    # Compare the decoded rows, independent of the installed zlib version.
    assert zlib.decompress(png.split(b'IDAT', 1)[1]) == zlib.decompress(
        generator.rib_texture().split(b'IDAT', 1)[1])
    for launcher in ('gazebo_world.launch.py', 'gazebo_sensor_world.launch.py'):
        launch = (PKG_ROOT / 'launch' / launcher).read_text(encoding='utf-8')
        assert "name='GAZEBO_RESOURCE_PATH'" in launch
        assert "value=FindPackageShare('rebar_gazebo')" in launch
