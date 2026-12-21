import math

import pytest

from robot_navigation.scan_utils import normalize_laser_range


def test_nan_self_filter_sample_remains_unknown():
    assert normalize_laser_range(
        math.nan,
        range_min_m=0.08,
        sensor_range_max_m=8.0,
        configured_range_max_m=8.0,
    ) is None


def test_positive_infinity_marks_observed_free_ray_to_maximum():
    sample = normalize_laser_range(
        math.inf,
        range_min_m=0.08,
        sensor_range_max_m=8.0,
        configured_range_max_m=6.0,
    )

    assert sample.distance_m == pytest.approx(6.0)
    assert sample.hit is False


def test_finite_hit_and_overrange_sample_are_classified_safely():
    hit = normalize_laser_range(1.25, 0.08, 8.0, 6.0)
    overrange = normalize_laser_range(7.0, 0.08, 8.0, 6.0)

    assert hit.distance_m == pytest.approx(1.25)
    assert hit.hit is True
    assert overrange.distance_m == pytest.approx(6.0)
    assert overrange.hit is False


def test_invalid_too_close_or_negative_infinity_is_ignored():
    assert normalize_laser_range(0.02, 0.08, 8.0, 8.0) is None
    assert normalize_laser_range(-math.inf, 0.08, 8.0, 8.0) is None
