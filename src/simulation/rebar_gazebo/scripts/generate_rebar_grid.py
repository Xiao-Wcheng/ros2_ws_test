#!/usr/bin/env python3
"""Generate the Gazebo Classic rebar field from one deterministic source."""

from math import cos, pi, sin, tan
from pathlib import Path
import struct
from typing import Iterable, Tuple
import zlib


FIELD_LENGTH = 5.0
REBAR_DIAMETER = 0.006
CLEARANCE = 0.025  # underside of the lower rod to top of the plate
REBAR_PITCH = 0.150
RIB_PITCH = 0.0045
RIB_HEIGHT = 0.00035  # visual relief only
RIB_ANGLE = pi/3
TILE_RIBS = 4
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


def rib_texture() -> bytes:
    """Bake a seamless steel relief tile using only Python's standard library."""
    size = 128
    pixels = bytearray()
    for row in range(size):
        pixels.append(0)  # PNG row filter
        axial = RIB_PITCH*TILE_RIBS*(row+.5)/size
        for col in range(size):
            # Mirror each half circumference to reverse the opposing ribs.
            u = (col+.5)/size
            arc = min(u, 1-u)*pi*REBAR_DIAMETER
            distance = (axial - arc/tan(RIB_ANGLE) + RIB_PITCH/2) % RIB_PITCH - RIB_PITCH/2
            phase = pi*min(1, max(-1, distance/.00075))
            slope = RIB_HEIGHT*pi/.0015*sin(phase)
            steel = round(87 + 11*(1+cos(phase)) + 62*slope)
            pixels.extend((steel, steel+8, steel+15))

    def chunk(kind, data):
        return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind+data))

    header = struct.pack('>IIBBBBB', size, size, 8, 2, 0, 0, 0)
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', header)
            + chunk(b'IDAT', zlib.compress(pixels, 9)) + chunk(b'IEND', b''))


def rib_material() -> str:
    """Gazebo Classic cylinder UVs run around the bar in U and along it in V."""
    return f"""material GRobot/RibbedSteel
{{
  technique
  {{
    pass
    {{
      ambient 0.8 0.8 0.8 1
      diffuse 0.8 0.8 0.8 1
      specular 0.22 0.23 0.24 1 28
      texture_unit
      {{
        texture g_robot_rebar.png
        tex_address_mode wrap
        scale 1 {RIB_PITCH*TILE_RIBS/FIELD_LENGTH:.8f}
        filtering anisotropic
        max_anisotropy 8
      }}
    }}
  }}
}}
"""


def rebar_visual(name: str, x: float, y: float, z: float, roll: float, pitch: float) -> str:
    """Visual ribs on nominal cylinders. The motion bridge controls support height."""
    return f"""
        <visual name="{name}">
          <pose>{x:.4f} {y:.4f} {z:.4f} {roll:.12f} {pitch:.12f} 0</pose>
          <geometry>
            <cylinder><radius>{REBAR_DIAMETER/2}</radius><length>{FIELD_LENGTH}</length></cylinder>
          </geometry>
          <material>
            <script>
              <uri>file://worlds/materials/scripts</uri>
              <uri>file://worlds/materials/textures</uri>
              <name>GRobot/RibbedSteel</name>
            </script>
          </material>
        </visual>
"""


def build_rebar_grid_model() -> str:
    """Two touching layers with the longitudinal guide bars on top."""
    count = int(round(FIELD_LENGTH / REBAR_PITCH)) + 1
    radius = REBAR_DIAMETER / 2
    centre = FIELD_LENGTH / 2
    visuals = [
        rebar_visual(f"rebar_x_{i:03d}", centre, i*REBAR_PITCH, CLEARANCE + radius, 0.0, pi/2)
        for i in range(count)
    ]
    visuals.extend(
        rebar_visual(f"rebar_y_{i:03d}", i*REBAR_PITCH, centre, CLEARANCE + 3*radius, -pi/2, 0.0)
        for i in range(count)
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
    material_dir = world_dir / 'materials'
    for folder in ('scripts', 'textures'):
        (material_dir / folder).mkdir(parents=True, exist_ok=True)
    (material_dir / 'scripts/g_robot_rebar.material').write_text(rib_material(), encoding='utf-8')
    (material_dir / 'textures/g_robot_rebar.png').write_bytes(rib_texture())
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
