import pytest

from rebar_navigation.grid import (
    LocalGrid,
    inflate_obstacles,
)
from rebar_navigation.geometry import FootprintBounds


def test_world_cell_round_trip_uses_cell_centres():
    grid = LocalGrid(center_x=1.0, center_y=-2.0, size_m=4.0, resolution_m=0.5)

    cell = grid.world_to_cell(1.24, -1.76)

    assert grid.cell_to_world(cell) == pytest.approx((1.25, -1.75))


def test_mark_ray_marks_free_cells_and_hit_endpoint_occupied():
    grid = LocalGrid(center_x=0.0, center_y=0.0, size_m=4.0, resolution_m=0.5)

    grid.mark_ray((0.0, 0.0), (1.5, 0.0), hit=True)

    assert grid.world_to_cell(0.0, 0.0) in grid.free_cells
    assert grid.world_to_cell(0.5, 0.0) in grid.free_cells
    assert grid.world_to_cell(1.0, 0.0) in grid.free_cells
    assert grid.world_to_cell(1.5, 0.0) in grid.occupied_cells
    assert grid.world_to_cell(1.5, 0.0) not in grid.free_cells


def test_unknown_cells_are_not_traversable():
    grid = LocalGrid(center_x=0.0, center_y=0.0, size_m=2.0, resolution_m=0.5)
    observed = grid.world_to_cell(0.0, 0.0)
    unknown = grid.world_to_cell(0.5, 0.5)
    grid.mark_free(observed)

    assert grid.is_traversable(observed, blocked_cells=set()) is True
    assert grid.is_traversable(unknown, blocked_cells=set()) is False


def test_asymmetric_inflation_respects_long_positive_x_overhang():
    grid = LocalGrid(center_x=0.0, center_y=0.0, size_m=4.0, resolution_m=0.1)
    obstacle = grid.world_to_cell(0.0, 0.0)
    grid.mark_occupied(obstacle)
    footprint = FootprintBounds(
        x_min=-0.4,
        x_max=0.8,
        y_min=-0.3,
        y_max=0.3,
    )

    blocked = inflate_obstacles(grid, footprint)

    # A base far to negative X still places its long +X overhang
    # on the obstacle.
    assert grid.world_to_cell(-0.7, 0.0) in blocked
    # A base equally far on +X does not overlap because its -X
    # overhang is short.
    assert grid.world_to_cell(0.7, 0.0) not in blocked


def test_footprint_safety_rejects_unknown_space_under_robot_rectangle():
    from rebar_navigation.grid import footprint_is_observed_free

    grid = LocalGrid(center_x=0.0, center_y=0.0, size_m=3.0, resolution_m=0.1)
    base = grid.world_to_cell(0.0, 0.0)
    footprint = FootprintBounds(-0.2, 0.2, -0.2, 0.2)

    # Mark only the base centre as free; the rest of the robot rectangle is
    # still unknown and therefore must not be considered collision-safe.
    grid.mark_free(base)
    assert footprint_is_observed_free(grid, base, footprint) is False

    base_x, base_y = grid.cell_to_world(base)
    for x_cell in range(grid.width_cells):
        for y_cell in range(grid.height_cells):
            x_m, y_m = grid.cell_to_world((x_cell, y_cell))
            if (
                base_x + footprint.x_min <= x_m <= base_x + footprint.x_max
                and base_y + footprint.y_min <= y_m <= base_y + footprint.y_max
            ):
                grid.mark_free((x_cell, y_cell))

    assert footprint_is_observed_free(grid, base, footprint) is True


def test_footprint_safety_rejects_known_obstacle_inside_rectangle():
    from rebar_navigation.grid import footprint_is_observed_free

    grid = LocalGrid(center_x=0.0, center_y=0.0, size_m=3.0, resolution_m=0.1)
    for x_cell in range(grid.width_cells):
        for y_cell in range(grid.height_cells):
            grid.mark_free((x_cell, y_cell))
    base = grid.world_to_cell(0.0, 0.0)
    footprint = FootprintBounds(-0.3, 0.3, -0.3, 0.3)
    grid.mark_occupied(grid.world_to_cell(0.2, 0.0))

    assert footprint_is_observed_free(grid, base, footprint) is False


def test_occlusion_shadow_removes_stale_free_space_behind_current_hit():
    from rebar_navigation.grid import mark_occlusion_shadow

    grid = LocalGrid(center_x=0.0, center_y=1.0, size_m=4.0, resolution_m=0.1)
    for x_cell in range(grid.width_cells):
        for y_cell in range(grid.height_cells):
            grid.mark_free((x_cell, y_cell))

    hit = grid.world_to_cell(0.0, 1.0)
    grid.mark_occupied(hit)
    mark_occlusion_shadow(
        grid,
        origin=(0.0, 0.0),
        endpoint=(0.0, 1.0),
        shadow_length_m=0.5,
    )

    assert hit in grid.occupied_cells
    for y_m in (1.1, 1.2, 1.3, 1.4, 1.5):
        cell = grid.world_to_cell(0.0, y_m)
        assert cell not in grid.free_cells
        assert cell not in grid.occupied_cells
    assert grid.world_to_cell(0.0, 1.7) in grid.free_cells


def test_mark_footprint_free_clears_current_robot_body_area():
    from rebar_navigation.grid import mark_footprint_free
    from rebar_navigation.geometry import FootprintBounds

    grid = LocalGrid(0.0, 0.0, 4.0, 0.05)
    footprint = FootprintBounds(-0.5, 0.8, -0.4, 0.4)
    mark_footprint_free(grid, (0.0, 0.0), footprint)
    for x in (-0.45, 0.0, 0.75):
        for y in (-0.35, 0.0, 0.35):
            assert grid.world_to_cell(x, y) in grid.free_cells
