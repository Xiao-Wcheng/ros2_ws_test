import pytest

from robot_navigation.detour_planner import AxisSegment
from robot_navigation.geometry import FootprintBounds
from robot_navigation.boundary_detour import (
    ObstacleBounds,
    build_boundary_detour_candidates,
    find_blocking_obstacle_bounds,
)


def test_find_blocking_obstacle_bounds_uses_nearest_cluster_on_route():
    segment = AxisSegment((0.0, 0.0), (0.0, 3.0))
    footprint = FootprintBounds(-0.44, 0.84, -0.43, 0.43)
    # A blocking box around y=1.2 plus unrelated wall points farther away.
    points = [
        (-0.20, 1.10), (0.00, 1.10), (0.20, 1.10),
        (-0.22, 1.20), (0.22, 1.20),
        (2.5, 0.0), (2.5, 0.2), (2.5, 0.4),
    ]
    bounds = find_blocking_obstacle_bounds(
        obstacle_points=points,
        current_point=(0.0, 0.6),
        original_segment=segment,
        footprint=footprint,
        cluster_gap_m=0.25,
        corridor_margin_m=0.10,
    )
    assert bounds is not None
    assert bounds.x_min == pytest.approx(-0.22)
    assert bounds.x_max == pytest.approx(0.22)
    assert bounds.y_min == pytest.approx(1.10)
    assert bounds.y_max == pytest.approx(1.20)


def test_plus_y_boundary_detour_uses_obstacle_max_boundary_and_body_extent():
    segment = AxisSegment((0.0, 0.0), (0.0, 3.0))
    footprint = FootprintBounds(-0.44, 0.84, -0.43, 0.43)
    obstacle = ObstacleBounds(-0.20, 0.20, 1.10, 1.30)

    candidates = build_boundary_detour_candidates(
        current_point=(0.0, 0.60),
        original_segment=segment,
        obstacle=obstacle,
        footprint=footprint,
        clearance_m=0.05,
        hidden_extent_m=0.30,
    )

    # Right route is shorter for this asymmetric footprint.
    right = candidates[0]
    assert right.side == '+X'
    # base_x + footprint.x_min >= obstacle.x_max + clearance
    assert right.waypoints[1][0] == pytest.approx(0.20 + 0.05 - (-0.44))
    # Rear of the robot must clear observed max-Y + hidden extent + clearance.
    expected_y = 1.30 + 0.30 + 0.05 - (-0.43)
    assert right.waypoints[2][1] == pytest.approx(expected_y)
    # Final leg returns to original coverage line.
    assert right.waypoints[-1][0] == pytest.approx(0.0)
    assert right.waypoints[-1][1] == pytest.approx(expected_y)


def test_minus_x_boundary_detour_is_orthogonal_and_returns_to_route():
    segment = AxisSegment((3.0, 0.0), (0.0, 0.0))
    footprint = FootprintBounds(-0.44, 0.84, -0.43, 0.43)
    obstacle = ObstacleBounds(1.4, 1.6, -0.2, 0.2)
    candidates = build_boundary_detour_candidates(
        current_point=(2.1, 0.0),
        original_segment=segment,
        obstacle=obstacle,
        footprint=footprint,
        clearance_m=0.05,
        hidden_extent_m=0.30,
    )
    assert len(candidates) == 2
    for candidate in candidates:
        for start, end in zip(candidate.waypoints, candidate.waypoints[1:]):
            assert start[0] == pytest.approx(end[0]) or start[1] == pytest.approx(end[1])
        assert candidate.waypoints[-1][1] == pytest.approx(0.0)

from robot_navigation.boundary_detour import boundary_path_is_clear


def test_boundary_path_clearance_rejects_wall_on_shorter_side():
    footprint = FootprintBounds(-0.44, 0.84, -0.43, 0.43)
    # Candidate goes right first; a wall point blocks that swept body region.
    waypoints = ((0.0, 0.6), (0.7, 0.6), (0.7, 2.0), (0.0, 2.0))
    assert not boundary_path_is_clear(
        waypoints,
        obstacle_points=[(0.4, 0.2)],
        footprint=footprint,
    )
    assert boundary_path_is_clear(
        waypoints,
        obstacle_points=[(-2.0, 0.0)],
        footprint=footprint,
    )
