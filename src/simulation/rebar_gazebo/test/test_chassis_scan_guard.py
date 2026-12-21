import pytest
import math

from chassis_scan_guard import nearest_directional_clearance_from_scan


def _scan_with_hit(angle_rad, distance_m, samples=721):
    angle_min = -math.pi
    angle_max = math.pi
    inc = (angle_max - angle_min) / (samples - 1)
    ranges = [math.inf] * samples
    index = round((angle_rad - angle_min) / inc)
    ranges[index] = distance_m
    return ranges, angle_min, inc


def test_plus_y_front_obstacle_is_detected_in_robot_corridor():
    ranges, angle_min, inc = _scan_with_hit(0.0, 1.20)
    clearance = nearest_directional_clearance_from_scan(
        ranges=ranges,
        angle_min=angle_min,
        angle_increment=inc,
        range_min=0.08,
        range_max=8.0,
        direction='+Y',
        laser_x_m=-0.14,
        laser_y_m=0.0,
        laser_yaw_rad=math.pi / 2.0,
        footprint_x_min_m=-0.4379,
        footprint_x_max_m=0.8447,
        footprint_y_min_m=-0.4325,
        footprint_y_max_m=0.4325,
        lateral_margin_m=0.10,
    )
    assert clearance is not None
    assert clearance == pytest.approx(1.20 - 0.4325, abs=0.02)


def test_plus_y_side_obstacle_does_not_trigger_corridor():
    ranges, angle_min, inc = _scan_with_hit(-math.pi / 2.0, 1.50)
    clearance = nearest_directional_clearance_from_scan(
        ranges=ranges,
        angle_min=angle_min,
        angle_increment=inc,
        range_min=0.08,
        range_max=8.0,
        direction='+Y',
        laser_x_m=-0.14,
        laser_y_m=0.0,
        laser_yaw_rad=math.pi / 2.0,
        footprint_x_min_m=-0.4379,
        footprint_x_max_m=0.8447,
        footprint_y_min_m=-0.4325,
        footprint_y_max_m=0.4325,
        lateral_margin_m=0.10,
    )
    assert clearance is None


def test_minus_y_obstacle_is_detected_behind_robot():
    ranges, angle_min, inc = _scan_with_hit(math.pi, 1.00)
    clearance = nearest_directional_clearance_from_scan(
        ranges=ranges,
        angle_min=angle_min,
        angle_increment=inc,
        range_min=0.08,
        range_max=8.0,
        direction='-Y',
        laser_x_m=-0.14,
        laser_y_m=0.0,
        laser_yaw_rad=math.pi / 2.0,
        footprint_x_min_m=-0.4379,
        footprint_x_max_m=0.8447,
        footprint_y_min_m=-0.4325,
        footprint_y_max_m=0.4325,
        lateral_margin_m=0.10,
    )
    assert clearance is not None
    assert clearance == pytest.approx(1.00 - 0.4325, abs=0.02)


def test_inf_and_nan_do_not_create_fake_obstacles():
    ranges = [math.inf, math.nan, math.inf]
    clearance = nearest_directional_clearance_from_scan(
        ranges=ranges,
        angle_min=-0.1,
        angle_increment=0.1,
        range_min=0.08,
        range_max=8.0,
        direction='+Y',
        laser_x_m=-0.14,
        laser_y_m=0.0,
        laser_yaw_rad=math.pi / 2.0,
        footprint_x_min_m=-0.4379,
        footprint_x_max_m=0.8447,
        footprint_y_min_m=-0.4325,
        footprint_y_max_m=0.4325,
        lateral_margin_m=0.10,
    )
    assert clearance is None


def test_all_cardinal_clearances_are_computed_from_one_scan():
    from chassis_scan_guard import cardinal_clearances_from_scan

    samples = 721
    angle_min = -math.pi
    inc = 2.0 * math.pi / (samples - 1)
    ranges = [math.inf] * samples
    for angle, distance in (
        (0.0, 1.20),
        (-math.pi / 2.0, 1.50),
        (math.pi / 2.0, 1.40),
        (math.pi, 1.10),
    ):
        index = round((angle - angle_min) / inc)
        ranges[index] = distance

    clearances = cardinal_clearances_from_scan(
        ranges=ranges,
        angle_min=angle_min,
        angle_increment=inc,
        range_min=0.08,
        range_max=8.0,
        laser_x_m=-0.14,
        laser_y_m=0.0,
        laser_yaw_rad=math.pi / 2.0,
        footprint_x_min_m=-0.4379,
        footprint_x_max_m=0.8447,
        footprint_y_min_m=-0.4325,
        footprint_y_max_m=0.4325,
        lateral_margin_m=0.10,
    )
    assert clearances['+Y'] is not None
    assert clearances['-Y'] is not None
    assert clearances['+X'] is not None
    assert clearances['-X'] is not None
