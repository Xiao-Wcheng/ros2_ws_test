"""Navigation-world acceptance tests for mapping and Gazebo state services."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import xml.etree.ElementTree as ET


PKG_ROOT = Path(__file__).resolve().parents[1]
GENERATOR_PATH = PKG_ROOT / 'scripts' / 'generate_rebar_grid.py'

spec = spec_from_file_location('generate_rebar_grid_nav', GENERATOR_PATH)
generator = module_from_spec(spec)
assert spec.loader is not None
spec.loader.exec_module(generator)


def _root():
    return ET.fromstring(generator.build_world_xml())


def test_world_has_lidar_visible_outer_boundary_around_7m_ground():
    root = _root()
    world = root.find('./world')
    assert world is not None
    names = {model.get('name') for model in world.findall('./model')}
    assert {
        'boundary_wall_south',
        'boundary_wall_north',
        'boundary_wall_west',
        'boundary_wall_east',
    }.issubset(names)

    for name in (
        'boundary_wall_south',
        'boundary_wall_north',
        'boundary_wall_west',
        'boundary_wall_east',
    ):
        model = world.find(f"./model[@name='{name}']")
        assert model is not None
        assert model.findtext('static') == 'true'
        size_text = model.findtext('./link/collision/geometry/box/size')
        assert size_text is not None
        height = float(size_text.split()[2])
        assert height >= 0.8


def test_world_loads_gazebo_ros_state_as_world_plugin():
    root = _root()
    plugin = root.find("./world/plugin[@name='gazebo_ros_state']")
    assert plugin is not None
    assert plugin.get('filename') == 'libgazebo_ros_state.so'


def test_generator_keeps_one_world_and_resolves_installed_layout(tmp_path):
    script = tmp_path / 'lib/rebar_gazebo/generate_rebar_grid.py'
    worlds = generator.default_world_dir(script)
    assert worlds == tmp_path / 'share/rebar_gazebo/worlds'
    assert generator.default_world_dir(GENERATOR_PATH) == PKG_ROOT / 'worlds'
    world, alias = generator.write_world_files(worlds)
    assert alias.is_symlink() and alias.samefile(world)
    assert alias.read_text() == generator.build_world_xml()
    generator.write_world_files(worlds)
    assert alias.samefile(world)


def test_navigation_test_obstacle_model_is_lidar_visible_and_compact():
    root = Path(__file__).parents[1]
    model = root / 'models' / 'navigation_test_obstacle.sdf'
    text = model.read_text(encoding='utf-8')
    assert '<static>true</static>' in text
    assert '<box>' in text
    assert '<size>0.45 0.20 0.80</size>' in text
    assert '<collision name="collision">' in text
