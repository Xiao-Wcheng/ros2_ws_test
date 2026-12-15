#!/usr/bin/env python3
"""Structural tests for the generated 5 m rebar Gazebo world."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import math
import xml.etree.ElementTree as ET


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

    assert _floats(
        x_visuals[0].findtext("geometry/box/size")
    ) == (5.0, 0.008, 0.001)
    assert _floats(
        y_visuals[0].findtext("geometry/box/size")
    ) == (0.008, 5.0, 0.001)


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
    spawn_x, spawn_y = 0.375, 0.300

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


def test_spawn_pose_is_unchanged():
    text = SPAWN_LAUNCH.read_text(encoding="utf-8")
    assert "'-x', '0.375'" in text
    assert "'-y', '0.3'" in text
    assert "'-z', '0.315'" in text
    assert "'-Y', '0.0'" in text


def test_committed_world_and_sdf_are_generated_from_same_xml():
    expected = generator.build_world_xml()
    world = (PKG_ROOT / "worlds" / "rebar_field.world").read_text(encoding="utf-8")
    sdf = (PKG_ROOT / "worlds" / "rebar_field.sdf").read_text(encoding="utf-8")
    assert world == expected
    assert sdf == expected


def _self_filter():
    module_spec = spec_from_file_location('lidar_self_filter_core', PKG_ROOT / 'scripts' / 'lidar_self_filter_core.py')
    module = module_from_spec(module_spec)
    module_spec.loader.exec_module(module)
    return module.mask_self_returns


def test_real_filter_preserves_near_obstacle_outside_physical_body():
    # 0.8 m / base bearing 28 deg is in the arm sector and nearer than 0.9 m,
    # but y=0.376 is outside the physical body (ymax=0.3325).
    filtered = _self_filter()([0.8], math.radians(28)-math.pi, 0.01,
        math.radians(150), math.radians(210), 0.9,
        body_bounds=[-0.3379, 0.7447, -0.3325, 0.3325],
        laser_x_m=-0.14, laser_y_m=0., laser_yaw_rad=math.pi)
    assert filtered == [0.8]


def test_real_filter_masks_only_body_hit_and_preserves_unknown():
    filtered = _self_filter()([0.5, math.nan, math.inf], -math.pi, 0.01,
        math.radians(150), math.radians(210), 0.9,
        body_bounds=[-0.3379, 0.7447, -0.3325, 0.3325],
        laser_x_m=-0.14, laser_y_m=0., laser_yaw_rad=math.pi)
    assert math.isnan(filtered[0])
    assert math.isnan(filtered[1])
    assert math.isinf(filtered[2])


def test_simulation_filter_default_keeps_existing_near_sector_behavior():
    filtered = _self_filter()([0.8, 1.0], -1.5, 0.01, -1.8, -1.2, 0.9)
    assert math.isnan(filtered[0])
    assert filtered[1] == 1.0
