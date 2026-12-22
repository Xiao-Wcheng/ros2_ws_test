"""Test physical body masking and the simulation sector filter."""

from importlib.util import module_from_spec, spec_from_file_location
import math
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace

import pytest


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


def test_sector_wraps_at_pi_and_range_and_angle_edges_are_inclusive():
    # Sample bearings 0, 90, 180, 270, 360 degrees, sector -90 to 90.
    ranges = [0.9, 0.2, 0.2, 0.7, math.nextafter(0.9, math.inf)]
    result = mask_self_returns(iter(ranges), 0.0, math.pi/2, -math.pi/2, math.pi/2, 0.9)
    assert [math.isnan(value) for value in result] == [True, True, False, True, False]
    assert result[2] == 0.2 and result[4] == ranges[4]


def test_body_boundary_overrides_sector_and_bad_ranges_are_untouched():
    ranges = [0.5, math.nextafter(0.5, math.inf), 0.0, -1.0, math.inf, -math.inf, math.nan]
    result = mask_self_returns(ranges, 0.0, 0.0, -1.8, -1.2, 0.9,
                               body_bounds=[-0.5, 0.5, -0.4, 0.4])
    assert math.isnan(result[0]) and math.isnan(result[-1])
    assert result[1:-1] == ranges[1:-1]
    assert ranges[0] == 0.5


def test_empty_scan_still_validates_body_and_mount():
    with pytest.raises(ValueError, match='body_bounds'):
        mask_self_returns([], 0, 1, -1, 1, 0.9, body_bounds=[0, 0, -1, 1])
    with pytest.raises(ValueError, match='laser mount'):
        mask_self_returns([], 0, 1, -1, 1, 0.9, body_bounds=[-1, 1, -1, 1], laser_x_m=math.nan)


def test_callback_replaces_ranges_without_copying_the_discarded_buffer(monkeypatch):
    class Ranges(list):
        def __deepcopy__(self, memo):
            raise AssertionError('source ranges copied before replacement')

    # Exercise the callback without a ROS runtime or a connected lidar.
    for name, exports in {
        'rclpy': {}, 'rclpy.node': {'Node': object},
        'rclpy.qos': {'qos_profile_sensor_data': object()},
        'sensor_msgs.msg': {'LaserScan': SimpleNamespace},
    }.items():
        monkeypatch.setitem(sys.modules, name, SimpleNamespace(**exports))
    monkeypatch.setitem(sys.modules, 'lidar_self_filter_core', module)
    node = runpy.run_path(str(CORE.with_name('lidar_self_filter.py')))['LidarSelfFilter']
    published = []
    receiver = SimpleNamespace(blocked_angle_min=-0.5, blocked_angle_max=0.5,
                               self_range_max=0.9, body_options={},
                               publisher=SimpleNamespace(publish=published.append))
    source = SimpleNamespace(ranges=Ranges([0.5, 0.2]), angle_min=0.0, angle_increment=1.0,
                             header='laser_link', intensities=[1.0, 2.0])
    node.scan_callback(receiver, source)
    output, = published
    assert output is not source and source.ranges == [0.5, 0.2]
    assert output.header == source.header and output.intensities == source.intensities
    assert math.isnan(output.ranges[0]) and output.ranges[1] == 0.2
