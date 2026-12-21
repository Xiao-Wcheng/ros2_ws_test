import math

from robot_navigation.detour_planner import AxisSegment, plan_return_detour
from robot_navigation.geometry import FootprintBounds
from robot_navigation.grid import LocalGrid
from robot_navigation.observed_space import ObservedSpace


def _ray_rectangle_distance(angle, x_min, x_max, y_min, y_max):
    direction_x = math.cos(angle)
    direction_y = math.sin(angle)
    candidates = []
    for x_value in (x_min, x_max):
        if abs(direction_x) > 1e-9:
            distance = x_value / direction_x
            y_value = distance * direction_y
            if distance > 0.0 and y_min <= y_value <= y_max:
                candidates.append(distance)
    for y_value in (y_min, y_max):
        if abs(direction_y) > 1e-9:
            distance = y_value / direction_y
            x_value = distance * direction_x
            if distance > 0.0 and x_min <= x_value <= x_max:
                candidates.append(distance)
    return min(candidates) if candidates else None


def test_previously_observed_route_can_detour_around_inserted_box():
    memory = ObservedSpace(resolution_m=0.05)
    angles = [
        -math.pi + index * 2.0 * math.pi / 720.0
        for index in range(720)
    ]

    for angle in angles:
        memory.mark_ray(
            (0.0, 0.0),
            (8.0 * math.cos(angle), 8.0 * math.sin(angle)),
            hit=False,
        )

    for angle in angles:
        distance = _ray_rectangle_distance(
            angle,
            x_min=-0.2,
            x_max=0.2,
            y_min=0.9,
            y_max=1.1,
        )
        hit = distance is not None
        ray_distance = distance if hit else 8.0
        memory.mark_ray(
            (0.0, 0.0),
            (
                ray_distance * math.cos(angle),
                ray_distance * math.sin(angle),
            ),
            hit=hit,
        )

    def build_grid(size_m):
        grid = LocalGrid(0.0, 1.0, size_m, 0.05)
        memory.populate_grid(grid)
        grid.mark_free_disc((0.0, 0.0), 0.15)
        return grid

    plan = plan_return_detour(
        grid_builder=build_grid,
        start_point=(0.0, 0.0),
        original_segment=AxisSegment((0.0, 0.0), (0.0, 2.0)),
        obstacles=tuple(
            memory.cell_to_world(cell)
            for cell in memory.occupied_cells
        ),
        footprint=FootprintBounds(
            -0.6379,
            1.0447,
            -0.6325,
            0.6325,
        ),
        window_sizes_m=(6.0,),
    )

    assert plan.success
    assert plan.return_point[1] >= 1.6
    assert any(abs(x_m) >= 0.8 for x_m, _ in plan.waypoints)
    assert plan.waypoints[-1][0] == 0.0
