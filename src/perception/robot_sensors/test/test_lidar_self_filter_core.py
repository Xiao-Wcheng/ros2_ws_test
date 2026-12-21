"""Test physical body masking and the simulation sector filter."""

from importlib.util import module_from_spec, spec_from_file_location
import math
from pathlib import Path


CORE = Path(__file__).resolve().parents[1] / 'scripts' / 'lidar_self_filter_core.py'
spec = spec_from_file_location('lidar_self_filter_core', CORE)
module = module_from_spec(spec)
assert spec.loader is not None
spec.loader.exec_module(module)
mask_self_returns = module.mask_self_returns


def test_real_filter_preserves_near_obstacle_outside_physical_body():
    # 0.8 m / base bearing 28 deg is in the arm sector and nearer than 0.9 m,
    # but y=0.376 is outside the physical body (ymax=0.3325).
    filtered = mask_self_returns(
        [0.8], math.radians(28) - math.pi, 0.01,
        math.radians(150), math.radians(210), 0.9,
        body_bounds=[-0.3379, 0.7447, -0.3325, 0.3325],
        laser_x_m=-0.14, laser_y_m=0.0, laser_yaw_rad=math.pi,
    )
    assert filtered == [0.8]


def test_real_filter_masks_only_body_hit_and_preserves_unknown():
    filtered = mask_self_returns(
        [0.5, math.nan, math.inf], -math.pi, 0.01,
        math.radians(150), math.radians(210), 0.9,
        body_bounds=[-0.3379, 0.7447, -0.3325, 0.3325],
        laser_x_m=-0.14, laser_y_m=0.0, laser_yaw_rad=math.pi,
    )
    assert math.isnan(filtered[0])
    assert math.isnan(filtered[1])
    assert math.isinf(filtered[2])


def test_simulation_filter_default_keeps_existing_near_sector_behavior():
    filtered = mask_self_returns([0.8, 1.0], -1.5, 0.01, -1.8, -1.2, 0.9)
    assert math.isnan(filtered[0])
    assert filtered[1] == 1.0
