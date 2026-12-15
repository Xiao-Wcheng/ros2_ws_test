import math

import pytest

from rebar_navigation.scan_geometry import (
    laser_point_to_base,
    scan_to_base_rays,
    observed_space_update_due,
)


def test_verified_laser_zero_degree_maps_to_robot_plus_y():
    point = laser_point_to_base(
        distance_m=1.0,
        angle_rad=0.0,
        laser_x_m=-0.14,
        laser_y_m=0.0,
        laser_yaw_rad=math.pi / 2.0,
    )
    assert point[0] == pytest.approx(-0.14, abs=1e-9)
    assert point[1] == pytest.approx(1.0, abs=1e-9)


def test_scan_rays_can_be_built_without_tf_using_odom_translation():
    rays = scan_to_base_rays(
        ranges=(1.0,),
        angle_min=0.0,
        angle_increment=1.0,
        range_min=0.08,
        sensor_range_max_m=8.0,
        configured_range_max_m=8.0,
        laser_x_m=-0.14,
        laser_y_m=0.0,
        laser_yaw_rad=math.pi / 2.0,
        odom_x_m=0.25,
        odom_y_m=0.50,
    )
    assert len(rays) == 1
    ray = rays[0]
    assert ray.origin == pytest.approx((0.11, 0.50))
    assert ray.endpoint == pytest.approx((0.11, 1.50))
    assert ray.hit


def test_observed_space_update_due_throttles_heavy_scan_bookkeeping():
    assert observed_space_update_due(
        last_update_wall_s=None,
        now_wall_s=10.0,
        update_frequency_hz=2.0,
    )
    assert not observed_space_update_due(
        last_update_wall_s=10.0,
        now_wall_s=10.49,
        update_frequency_hz=2.0,
    )
    assert observed_space_update_due(
        last_update_wall_s=10.0,
        now_wall_s=10.50,
        update_frequency_hz=2.0,
    )
