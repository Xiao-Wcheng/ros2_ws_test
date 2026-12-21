#!/usr/bin/env python3
"""Generate the Gazebo Classic rebar field from one deterministic source."""

from pathlib import Path
from typing import Iterable, Tuple


FIELD_LENGTH = 5.0
REBAR_WIDTH = 0.008
REBAR_HEIGHT = 0.001
REBAR_PITCH = 0.150
GROUND_LENGTH = 7.0
GROUND_THICKNESS = 0.020
GROUND_CENTER_X = 2.5
GROUND_CENTER_Y = 2.5
BOUNDARY_WALL_THICKNESS = 0.08
BOUNDARY_WALL_HEIGHT = 1.00
BOUNDARY_COLOR = "0.35 0.35 0.35 1"

# name, (x, y), (size_x, size_y, height), RGBA
STATIC_OBSTACLES = (
    (
        "static_obstacle_1",
        (2.80, 3.20),
        (0.60, 0.80, 1.00),
        "0.85 0.25 0.10 1",
    ),
    (
        "static_obstacle_2",
        (4.10, 1.80),
        (0.70, 0.60, 0.90),
        "0.20 0.45 0.80 1",
    ),
)


def boundary_models() -> Tuple[Tuple[str, Tuple[float, float], Tuple[float, float, float], str], ...]:
    """Return four lidar-visible walls around the 7 m ground plate."""
    half = GROUND_LENGTH / 2.0
    x_min = GROUND_CENTER_X - half
    x_max = GROUND_CENTER_X + half
    y_min = GROUND_CENTER_Y - half
    y_max = GROUND_CENTER_Y + half
    span = GROUND_LENGTH + BOUNDARY_WALL_THICKNESS
    return (
        (
            "boundary_wall_south",
            (GROUND_CENTER_X, y_min),
            (span, BOUNDARY_WALL_THICKNESS, BOUNDARY_WALL_HEIGHT),
            BOUNDARY_COLOR,
        ),
        (
            "boundary_wall_north",
            (GROUND_CENTER_X, y_max),
            (span, BOUNDARY_WALL_THICKNESS, BOUNDARY_WALL_HEIGHT),
            BOUNDARY_COLOR,
        ),
        (
            "boundary_wall_west",
            (x_min, GROUND_CENTER_Y),
            (BOUNDARY_WALL_THICKNESS, span, BOUNDARY_WALL_HEIGHT),
            BOUNDARY_COLOR,
        ),
        (
            "boundary_wall_east",
            (x_max, GROUND_CENTER_Y),
            (BOUNDARY_WALL_THICKNESS, span, BOUNDARY_WALL_HEIGHT),
            BOUNDARY_COLOR,
        ),
    )


def _format_pose(values: Iterable[float]) -> str:
    """Format a six-axis SDF pose consistently."""
    return " ".join(f"{value:.4f}" for value in values)


def _format_size(values: Iterable[float]) -> str:
    """Format a three-axis geometry size consistently."""
    return " ".join(f"{value:.4f}" for value in values)


def box_model(
    name: str,
    pose: Tuple[float, float, float],
    size: Tuple[float, float, float],
    color: str,
) -> str:
    """Return one static box model with visual and collision geometry."""
    x, y, z = pose
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{_format_pose((x, y, z, 0.0, 0.0, 0.0))}</pose>
      <link name="link">
        <visual name="visual">
          <geometry>
            <box><size>{_format_size(size)}</size></box>
          </geometry>
          <material>
            <ambient>{color}</ambient>
            <diffuse>{color}</diffuse>
          </material>
        </visual>
        <collision name="collision">
          <geometry>
            <box><size>{_format_size(size)}</size></box>
          </geometry>
        </collision>
      </link>
    </model>
"""


def rebar_visual(
    name: str,
    pose: Tuple[float, float, float],
    size: Tuple[float, float, float],
) -> str:
    """Return one visual-only rebar element inside the shared grid link."""
    x, y, z = pose
    return f"""
        <visual name="{name}">
          <pose>{_format_pose((x, y, z, 0.0, 0.0, 0.0))}</pose>
          <geometry>
            <box><size>{_format_size(size)}</size></box>
          </geometry>
          <material>
            <ambient>0.02 0.02 0.02 1</ambient>
            <diffuse>0.02 0.02 0.02 1</diffuse>
          </material>
        </visual>
"""


def build_rebar_grid_model() -> str:
    """Build one static model containing all visual-only rebar lines."""
    count = int(round(FIELD_LENGTH / REBAR_PITCH)) + 1
    visuals = []

    for index in range(count):
        y = index * REBAR_PITCH
        visuals.append(
            rebar_visual(
                f"rebar_x_{index:03d}",
                (FIELD_LENGTH / 2.0, y, REBAR_HEIGHT / 2.0),
                (FIELD_LENGTH, REBAR_WIDTH, REBAR_HEIGHT),
            )
        )

    for index in range(count):
        x = index * REBAR_PITCH
        visuals.append(
            rebar_visual(
                f"rebar_y_{index:03d}",
                (x, FIELD_LENGTH / 2.0, REBAR_HEIGHT * 1.5),
                (REBAR_WIDTH, FIELD_LENGTH, REBAR_HEIGHT),
            )
        )

    return f"""
    <model name="rebar_grid">
      <static>true</static>
      <pose>0 0 0 0 0 0</pose>
      <link name="grid_link">
        {''.join(visuals)}
      </link>
    </model>
"""


def build_world_xml() -> str:
    """Return the complete Gazebo world XML."""
    ground = box_model(
        "ground_plate",
        (
            GROUND_CENTER_X,
            GROUND_CENTER_Y,
            -GROUND_THICKNESS / 2.0,
        ),
        (GROUND_LENGTH, GROUND_LENGTH, GROUND_THICKNESS),
        "0.50 0.50 0.50 1",
    )

    obstacles = []
    for name, (x, y), size, color in STATIC_OBSTACLES:
        obstacles.append(
            box_model(
                name,
                (x, y, size[2] / 2.0),
                size,
                color,
            )
        )

    boundaries = []
    for name, (x, y), size, color in boundary_models():
        boundaries.append(
            box_model(
                name,
                (x, y, size[2] / 2.0),
                size,
                color,
            )
        )

    state_plugin = """
    <plugin name="gazebo_ros_state"
            filename="libgazebo_ros_state.so">
      <ros>
        <namespace>/</namespace>
      </ros>
    </plugin>
"""

    return f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="rebar_field_world">
    <physics name="default_physics" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <scene>
      <ambient>0.5 0.5 0.5 1</ambient>
      <background>0.8 0.8 0.8 1</background>
      <shadows>true</shadows>
    </scene>

    <light name="sun" type="directional">
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.5 -1</direction>
    </light>

    {ground}
    {build_rebar_grid_model()}
    {''.join(obstacles)}
    {''.join(boundaries)}
    {state_plugin}
  </world>
</sdf>
"""


def default_world_dir(script: Path) -> Path:
    # An installed script lives under <prefix>/lib/rebar_gazebo.
    folder = script.resolve().parent
    if folder.name == "rebar_gazebo" and folder.parent.name == "lib":
        return folder.parents[1] / "share" / folder.name / "worlds"
    return folder.parent / "worlds"


def write_world_files(world_dir: Path) -> Tuple[Path, Path]:
    """Keep the SDF extension as an alias of the world used by Gazebo."""
    world_dir.mkdir(parents=True, exist_ok=True)
    world_xml = build_world_xml()
    world_path = world_dir / "rebar_field.world"
    sdf_path = world_dir / "rebar_field.sdf"
    if sdf_path.exists() or sdf_path.is_symlink():
        if not world_path.exists() or not sdf_path.samefile(world_path):
            raise FileExistsError(f"Refusing to overwrite an independent SDF: {sdf_path}")
    world_path.write_text(world_xml, encoding="utf-8")
    if not sdf_path.exists():
        sdf_path.symlink_to(world_path.name)
    return world_path, sdf_path


def main() -> None:
    """Generate both world file variants in the rebar_gazebo package."""
    world_path, sdf_path = write_world_files(default_world_dir(Path(__file__)))
    count = int(round(FIELD_LENGTH / REBAR_PITCH)) + 1
    print(f"Generated: {world_path}")
    print(f"Generated: {sdf_path}")
    print(f"Rebar visuals: {count} + {count} = {count * 2}")
    print(f"Static obstacles: {len(STATIC_OBSTACLES)}")
    print(f"Boundary walls: {len(boundary_models())}")


if __name__ == "__main__":
    main()
