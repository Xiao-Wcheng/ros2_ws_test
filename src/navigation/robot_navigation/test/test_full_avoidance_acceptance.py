"""Acceptance-level pure test for the real orthogonal avoidance workflow."""

from rebar_coverage.path_executor import (
    ExecutionState,
    PathExecutionStateMachine,
    waypoints_to_motion_steps,
)
from rebar_coverage.path_generator import MotionStep
from robot_navigation.detour_planner import (
    AxisSegment,
    orthogonal_path_is_safe,
    plan_return_detour,
)
from robot_navigation.geometry import (
    FootprintBounds,
    directional_obstacle_clearance,
    stopping_lookahead_distance,
)
from robot_navigation.grid import (
    LocalGrid,
    inflate_obstacles,
    mark_occlusion_shadow,
)
from robot_navigation.manager_core import Action, ManagerState, ObstacleManagerCore


PHYSICAL_FOOTPRINT = FootprintBounds(
    -0.4379,
    0.8447,
    -0.4325,
    0.4325,
)
PLANNING_FOOTPRINT = PHYSICAL_FOOTPRINT.expanded(0.20)
OBSTACLE_FRONT_Y = 1.80  # odom; world y = 2.10 m in the demo.
STOPPED_Y = 0.58


def _box_front_hits():
    return tuple(
        (x_index * 0.05, OBSTACLE_FRONT_Y)
        for x_index in range(-4, 5)
    )


def _observed_demo_grid(size_m: float) -> LocalGrid:
    """Model a previously mapped area with a newly inserted obstacle."""
    grid = LocalGrid(
        center_x=0.0,
        center_y=STOPPED_Y,
        size_m=size_m,
        resolution_m=0.05,
    )
    for x_cell in range(grid.width_cells):
        for y_cell in range(grid.height_cells):
            grid.mark_free((x_cell, y_cell))

    for obstacle in _box_front_hits():
        grid.mark_occupied(grid.world_to_cell(*obstacle))
        mark_occlusion_shadow(
            grid=grid,
            origin=(0.0, 0.0),
            endpoint=obstacle,
            shadow_length_m=0.50,
        )
    grid.mark_free_disc((0.0, STOPPED_Y), radius_m=0.15)
    return grid


def _complete_active_step(machine: PathExecutionStateMachine) -> None:
    """Issue one cardinal motion step and place odom at its exact target."""
    assert machine.state is ExecutionState.READY
    commands = [machine.next_command() for _ in range(3)]
    assert all(command is not None for command in commands)
    assert machine.state is ExecutionState.WAITING_FOR_TARGET
    target = machine.active_step
    assert target is not None
    machine.update_odom(
        target.target_x_m,
        target.target_y_m,
        0.0,
        0.0,
    )


def test_red_scan_point_stops_then_waits_plans_detours_and_returns():
    """Exercise the complete acceptance flow without ROS/Gazebo timing noise."""
    obstacle_hits = _box_front_hits()

    # 1) The current /scan red points must trigger *before* footprint collision.
    clearance = directional_obstacle_clearance(
        obstacles=obstacle_hits,
        base_x=0.0,
        base_y=STOPPED_Y,
        direction='+Y',
        footprint=PLANNING_FOOTPRINT,
    )
    lookahead = stopping_lookahead_distance(
        speed_m_s=0.15,
        minimum_lookahead_m=0.60,
        reaction_time_s=0.25,
        deceleration_m_s2=0.40,
        stop_buffer_m=0.15,
    )
    assert clearance is not None
    assert clearance <= lookahead
    physical_front_y = STOPPED_Y + PHYSICAL_FOOTPRINT.y_max
    assert physical_front_y < OBSTACLE_FRONT_Y
    assert OBSTACLE_FRONT_Y - physical_front_y > 0.70

    # 2) The low-level bridge owns the real stop. Once that physical stop is
    # reported, the high-level state machine waits 5 s and requests planning.
    manager = ObstacleManagerCore(
        wait_timeout_s=5.0,
        clear_confirm_s=1.0,
        replan_retry_s=2.0,
    )
    manager.state = ManagerState.PAUSE_REQUESTED
    assert manager.update(
        now_s=0.2,
        coverage_state='PAUSED',
        active_source='coverage',
        hazard=True,
        scan_fresh=True,
        robot_stopped=True,
    ) == ()
    assert manager.update(
        now_s=5.0,
        coverage_state='PAUSED',
        active_source='coverage',
        hazard=True,
        scan_fresh=True,
        robot_stopped=True,
    ) == ()
    assert manager.update(
        now_s=5.21,
        coverage_state='PAUSED',
        active_source='coverage',
        hazard=True,
        scan_fresh=True,
        robot_stopped=True,
    ) == (Action.REQUEST_PLAN,)

    # 3) Planner treats unknown/occluded space as unsafe and returns a cardinal
    # path whose *whole asymmetric footprint* is collision-free.
    original_remaining = AxisSegment(
        (0.0, STOPPED_Y),
        (0.0, 3.0),
    )
    plan = plan_return_detour(
        grid_builder=_observed_demo_grid,
        start_point=(0.0, STOPPED_Y),
        original_segment=original_remaining,
        obstacles=obstacle_hits,
        footprint=PLANNING_FOOTPRINT,
        window_sizes_m=(6.0, 10.0, 14.0),
        return_search_step_m=0.10,
        return_clearance_m=0.10,
    )
    assert plan.success, plan.reason
    assert plan.return_point is not None
    assert plan.return_point[0] == 0.0
    assert 2.90 <= plan.return_point[1] <= 3.0
    assert plan.window_size_m in (10.0, 14.0)
    assert any(abs(x_m) > 0.80 for x_m, _ in plan.waypoints)
    for start, end in zip(plan.waypoints, plan.waypoints[1:]):
        dx = abs(end[0] - start[0])
        dy = abs(end[1] - start[1])
        assert not (dx > 1e-9 and dy > 1e-9)

    grid = _observed_demo_grid(plan.window_size_m)
    blocked = inflate_obstacles(grid, PLANNING_FOOTPRINT)
    assert orthogonal_path_is_safe(
        grid=grid,
        waypoints=plan.waypoints,
        blocked_cells=blocked,
        footprint=PLANNING_FOOTPRINT,
    )

    # 4) The existing chassis executor accepts the temporary detour, keeps the
    # unfinished original task, returns to it, and continues the next +X leg.
    coverage_steps = [
        MotionStep('+Y', 3.0, 0.15, 0.0, 3.0, 0.0),
        MotionStep('+X', 0.45, 0.10, 0.45, 3.0, 3.0),
        MotionStep('-Y', 3.0, 0.15, 0.45, 0.0, 0.0),
    ]
    executor = PathExecutionStateMachine(
        coverage_steps,
        position_tolerance_m=0.01,
        velocity_tolerance_m_s=0.001,
        rebar_pitch_m=0.15,
    )
    executor.update_odom(0.0, 0.0, 0.0, 0.0)
    assert executor.state is ExecutionState.READY
    assert [executor.next_command() for _ in range(3)]
    assert executor.state is ExecutionState.WAITING_FOR_TARGET
    executor.update_odom(0.0, STOPPED_Y, 0.15, 0.0)
    assert executor.pause()
    executor.update_odom(0.0, STOPPED_Y, 0.0, 0.0)

    detour_steps = waypoints_to_motion_steps(
        plan.waypoints,
        longitudinal_speed_m_s=0.15,
        lateral_speed_m_s=0.10,
        rebar_pitch_m=0.15,
    )
    assert detour_steps
    assert all(
        step.direction in ('+X', '-X', '+Y', '-Y')
        for step in detour_steps
    )
    assert executor.inject_detour(detour_steps)

    while executor.active_source == 'detour':
        _complete_active_step(executor)

    # Returning near the original line does not delete the original task.
    # The executor finishes the small remaining +Y distance, then advances to
    # the original +X coverage step.
    assert executor.active_source == 'coverage'
    assert executor.state is ExecutionState.READY
    assert executor.original_step is coverage_steps[0]
    assert executor.original_step.direction == '+Y'
    _complete_active_step(executor)
    assert executor.original_step is coverage_steps[1]
    assert executor.original_step.direction == '+X'
