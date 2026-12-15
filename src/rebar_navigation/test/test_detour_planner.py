import pytest

from rebar_navigation.detour_planner import (
    AxisSegment,
    orthogonal_path_is_safe,
    plan_return_detour,
    required_return_progress,
)
from rebar_navigation.geometry import FootprintBounds
from rebar_navigation.grid import LocalGrid


def build_fully_observed_grid(size_m, obstacles, resolution=0.1):
    grid = LocalGrid(0.0, 1.0, size_m=size_m, resolution_m=resolution)
    for x in range(grid.width_cells):
        for y in range(grid.height_cells):
            grid.mark_free((x, y))
    for obstacle in obstacles:
        grid.mark_occupied(grid.world_to_cell(*obstacle))
    return grid


def test_required_return_progress_places_base_beyond_obstacle():
    segment = AxisSegment((0.0, 0.0), (0.0, 3.0))
    footprint = FootprintBounds(-0.2, 0.2, -0.3, 0.3)

    progress = required_return_progress(
        segment=segment,
        obstacles=[(0.0, 1.0)],
        footprint=footprint,
        clearance_m=0.1,
    )

    assert progress == pytest.approx(1.4)


def test_detour_returns_to_original_line_beyond_obstacle():
    obstacles = [(0.0, 1.0)]
    footprint = FootprintBounds(-0.2, 0.2, -0.2, 0.2)
    segment = AxisSegment((0.0, 0.0), (0.0, 2.5))

    plan = plan_return_detour(
        grid_builder=lambda size: build_fully_observed_grid(size, obstacles),
        original_segment=segment,
        obstacles=obstacles,
        footprint=footprint,
        window_sizes_m=(4.0, 6.0),
        return_search_step_m=0.1,
        return_clearance_m=0.1,
    )

    assert plan.success is True
    assert plan.return_point[0] == pytest.approx(0.0, abs=0.11)
    assert plan.return_point[1] >= 1.3
    assert plan.waypoints[0] == pytest.approx((0.0, 0.0))
    assert plan.waypoints[-1] == pytest.approx(plan.return_point)
    assert all(
        abs(x2 - x1) < 1e-9 or abs(y2 - y1) < 1e-9
        for (x1, y1), (x2, y2) in zip(plan.waypoints, plan.waypoints[1:])
    )


def test_saved_return_point_is_reused_after_replanning_when_safe():
    obstacles = [(0.0, 1.0), (0.6, 0.8)]
    footprint = FootprintBounds(-0.15, 0.15, -0.15, 0.15)
    original = AxisSegment((0.0, 0.0), (0.0, 2.5))
    preferred = (0.0, 1.6)

    plan = plan_return_detour(
        grid_builder=lambda size: build_fully_observed_grid(size, obstacles),
        original_segment=original,
        obstacles=obstacles,
        footprint=footprint,
        window_sizes_m=(4.0,),
        preferred_return_point=preferred,
    )

    assert plan.success is True
    assert plan.return_point == pytest.approx(preferred)


def test_no_path_returns_structured_failure():
    footprint = FootprintBounds(-0.2, 0.2, -0.2, 0.2)
    segment = AxisSegment((0.0, 0.0), (0.0, 1.0))

    def blocked_grid(size):
        grid = LocalGrid(0.0, 0.5, size_m=size, resolution_m=0.1)
        grid.mark_free(grid.world_to_cell(0.0, 0.0))
        return grid

    plan = plan_return_detour(
        grid_builder=blocked_grid,
        original_segment=segment,
        obstacles=[(0.0, 0.4)],
        footprint=footprint,
        window_sizes_m=(2.0, 4.0),
    )

    assert plan.success is False
    assert plan.waypoints == ()
    assert plan.reason == 'no_safe_orthogonal_path'


def test_replan_can_start_off_original_route_and_keep_saved_return_goal():
    obstacles = [(0.0, 1.0), (0.5, 0.7)]
    footprint = FootprintBounds(-0.15, 0.15, -0.15, 0.15)
    original = AxisSegment((0.0, 0.0), (0.0, 2.5))

    plan = plan_return_detour(
        grid_builder=lambda size: build_fully_observed_grid(size, obstacles),
        start_point=(0.8, 0.4),
        original_segment=original,
        obstacles=obstacles,
        footprint=footprint,
        window_sizes_m=(4.0,),
        preferred_return_point=(0.0, 1.6),
    )

    assert plan.success is True
    assert plan.waypoints[0] == pytest.approx((0.8, 0.4))
    assert plan.return_point == pytest.approx((0.0, 1.6))


def test_final_metric_path_validation_rejects_blocked_segment():
    grid = build_fully_observed_grid(4.0, obstacles=[], resolution=0.1)
    blocked_cell = grid.world_to_cell(0.5, 0.0)
    blocked = {blocked_cell}

    assert not orthogonal_path_is_safe(
        grid,
        waypoints=((0.0, 0.0), (1.0, 0.0)),
        blocked_cells=blocked,
    )


def test_final_metric_path_validation_rejects_unknown_and_diagonal():
    grid = LocalGrid(0.0, 0.0, size_m=2.0, resolution_m=0.1)
    for x in range(grid.width_cells):
        grid.mark_free((x, grid.world_to_cell(0.0, 0.0)[1]))

    assert not orthogonal_path_is_safe(
        grid,
        waypoints=((0.0, 0.0), (0.0, 0.5)),
        blocked_cells=set(),
    )
    assert not orthogonal_path_is_safe(
        grid,
        waypoints=((0.0, 0.0), (0.5, 0.5)),
        blocked_cells=set(),
    )


def test_final_metric_path_validation_accepts_observed_orthogonal_route():
    grid = build_fully_observed_grid(4.0, obstacles=[], resolution=0.1)
    assert orthogonal_path_is_safe(
        grid,
        waypoints=((0.0, 0.0), (0.6, 0.0), (0.6, 0.8)),
        blocked_cells=set(),
    )


def test_detour_does_not_put_expanded_footprint_into_unknown_space():
    footprint = FootprintBounds(-0.2, 0.2, -0.2, 0.2)
    segment = AxisSegment((0.0, 0.0), (0.0, 1.5))

    def corridor_only_grid(size):
        grid = LocalGrid(0.0, 0.75, size_m=size, resolution_m=0.1)
        # A one-cell-wide centre line is known free.  A centre-point planner
        # could use it, but the full robot footprint would extend into unknown.
        x_cell = grid.world_to_cell(0.0, 0.0)[0]
        for y_cell in range(grid.height_cells):
            grid.mark_free((x_cell, y_cell))
        return grid

    plan = plan_return_detour(
        grid_builder=corridor_only_grid,
        original_segment=segment,
        obstacles=((0.0, 0.6),),
        footprint=footprint,
        window_sizes_m=(2.0,),
    )

    assert plan.success is False
    assert plan.reason == 'no_safe_orthogonal_path'
