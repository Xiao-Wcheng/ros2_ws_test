"""Geometry regression using the actual yellow demo obstacle placement."""

import math
from pathlib import Path

from robot_navigation.detour_planner import AxisSegment, plan_return_detour
from robot_navigation.geometry import FootprintBounds
from robot_navigation.grid import (
    LocalGrid,
    mark_footprint_free,
    mark_occlusion_shadow,
)
from robot_navigation.observed_space import ObservedSpace
from robot_navigation.scan_geometry import scan_to_base_rays

LASER_X = -0.14
LASER_Y = 0.0
LASER_YAW = math.pi / 2.0
PHYSICAL = FootprintBounds(-0.4379, 0.8447, -0.4325, 0.4325)
PLANNING = PHYSICAL.expanded(0.20)
# navigation_test_obstacle: world x=.375, y=2.20, size .45 x .20.
# odom origin is world (.375, .300).
BOX = (-0.225, 0.225, 1.80, 2.00)


def _ray_box_distance(origin, direction, box):
    ox, oy = origin
    dx, dy = direction
    x_min, x_max, y_min, y_max = box
    hits = []
    for x in (x_min, x_max):
        if abs(dx) > 1e-12:
            t = (x - ox) / dx
            y = oy + t * dy
            if t > 0.0 and y_min <= y <= y_max:
                hits.append(t)
    for y in (y_min, y_max):
        if abs(dy) > 1e-12:
            t = (y - oy) / dy
            x = ox + t * dx
            if t > 0.0 and x_min <= x <= x_max:
                hits.append(t)
    return min(hits) if hits else None


def _scan_at_base_y(base_y, samples=720):
    angle_min = -math.pi
    angle_increment = 2.0 * math.pi / (samples - 1)
    origin = (LASER_X, base_y + LASER_Y)
    ranges = []
    for index in range(samples):
        laser_angle = angle_min + index * angle_increment
        base_angle = laser_angle + LASER_YAW
        distance = _ray_box_distance(
            origin,
            (math.cos(base_angle), math.sin(base_angle)),
            BOX,
        )
        ranges.append(math.inf if distance is None else distance)
    return ranges, angle_min, angle_increment


def test_demo_obstacle_forces_stop_before_contact_then_can_be_planned_around(monkeypatch):
    # The simulator installs this helper beside its bridge, outside site-packages.
    scripts = Path(__file__).resolve().parents[3] / 'simulation' / 'rebar_gazebo' / 'scripts'
    monkeypatch.syspath_prepend(str(scripts))
    from chassis_scan_guard import nearest_directional_clearance_from_scan

    # Around y=.78 the physical front remains well before the box, but the
    # configured 0.60 m safety clearance has been crossed.
    stopped_y = 0.78
    ranges, angle_min, angle_increment = _scan_at_base_y(stopped_y)
    clearance = nearest_directional_clearance_from_scan(
        ranges=ranges,
        angle_min=angle_min,
        angle_increment=angle_increment,
        range_min=0.08,
        range_max=8.0,
        direction='+Y',
        laser_x_m=LASER_X,
        laser_y_m=LASER_Y,
        laser_yaw_rad=LASER_YAW,
        footprint_x_min_m=PHYSICAL.x_min,
        footprint_x_max_m=PHYSICAL.x_max,
        footprint_y_min_m=PHYSICAL.y_min,
        footprint_y_max_m=PHYSICAL.y_max,
        lateral_margin_m=0.10,
    )
    assert clearance is not None
    assert clearance <= 0.60
    assert stopped_y + PHYSICAL.y_max < BOX[2]

    memory = ObservedSpace(0.05)
    rays = scan_to_base_rays(
        ranges=ranges,
        angle_min=angle_min,
        angle_increment=angle_increment,
        range_min=0.08,
        sensor_range_max_m=8.0,
        configured_range_max_m=8.0,
        laser_x_m=LASER_X,
        laser_y_m=LASER_Y,
        laser_yaw_rad=LASER_YAW,
        odom_x_m=0.0,
        odom_y_m=stopped_y,
    )
    obstacles = []
    for ray in rays:
        memory.mark_ray(ray.origin, ray.endpoint, ray.hit)
        if ray.hit:
            obstacles.append(ray.endpoint)

    def build_grid(size_m):
        grid = LocalGrid(0.0, stopped_y, size_m, 0.05)
        memory.populate_grid(grid)
        for ray in rays:
            if ray.hit:
                mark_occlusion_shadow(
                    grid, ray.origin, ray.endpoint, 0.50
                )
        mark_footprint_free(grid, (0.0, stopped_y), PLANNING)
        return grid

    plan = plan_return_detour(
        grid_builder=build_grid,
        start_point=(0.0, stopped_y),
        original_segment=AxisSegment((0.0, 0.0), (0.0, 3.0)),
        obstacles=obstacles,
        footprint=PLANNING,
        window_sizes_m=(6.0, 10.0, 14.0),
        return_search_step_m=0.10,
        return_clearance_m=0.10,
        unknown_is_blocked=False,
    )
    assert plan.success, plan.reason
    assert plan.waypoints[0] == (0.0, stopped_y)
    assert plan.waypoints[-1][0] == 0.0
    assert plan.waypoints[-1][1] > BOX[3]
    assert any(abs(x) > 0.80 for x, _ in plan.waypoints)
    for start, end in zip(plan.waypoints, plan.waypoints[1:]):
        assert start[0] == end[0] or start[1] == end[1]
