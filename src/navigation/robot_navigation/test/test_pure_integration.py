from rebar_coverage.path_executor import (
    ExecutionState,
    PathExecutionStateMachine,
    waypoints_to_motion_steps,
)
from rebar_coverage.path_generator import MotionStep
from robot_navigation.detour_planner import AxisSegment, plan_return_detour
from robot_navigation.geometry import FootprintBounds
from robot_navigation.grid import LocalGrid


def _fully_observed_grid(size_m):
    grid = LocalGrid(0.0, 1.0, size_m=size_m, resolution_m=0.05)
    for x_cell in range(grid.width_cells):
        for y_cell in range(grid.height_cells):
            grid.mark_free((x_cell, y_cell))
    grid.mark_occupied(grid.world_to_cell(0.0, 0.8))
    return grid


def _finish_active_step(machine):
    assert machine.state is ExecutionState.READY
    assert [machine.next_command() for _ in range(3)]
    assert machine.state is ExecutionState.WAITING_FOR_TARGET
    target = machine.active_step
    machine.update_odom(
        target.target_x_m,
        target.target_y_m,
        0.0,
        0.0,
    )


def test_detour_plan_executes_and_returns_to_unfinished_coverage_segment():
    original = AxisSegment((0.0, 0.0), (0.0, 2.0))
    footprint = FootprintBounds(-0.6379, 1.0447, -0.6325, 0.6325)
    plan = plan_return_detour(
        grid_builder=_fully_observed_grid,
        start_point=(0.0, 0.0),
        original_segment=original,
        obstacles=((0.0, 0.8),),
        footprint=footprint,
        window_sizes_m=(6.0,),
        return_search_step_m=0.1,
        return_clearance_m=0.1,
    )

    assert plan.success
    assert plan.return_point[1] > 1.4
    detour_steps = waypoints_to_motion_steps(
        plan.waypoints,
        longitudinal_speed_m_s=0.15,
        lateral_speed_m_s=0.10,
        rebar_pitch_m=0.15,
    )
    assert all(
        step.direction in ('+X', '-X', '+Y', '-Y')
        for step in detour_steps
    )

    original_step = MotionStep(
        direction='+Y',
        distance_m=2.0,
        speed_m_s=0.15,
        target_x_m=0.0,
        target_y_m=2.0,
        rebar_count=0.0,
    )
    machine = PathExecutionStateMachine([original_step], rebar_pitch_m=0.15)
    machine.update_odom(0.0, 0.0, 0.0, 0.0)
    assert machine.pause()
    assert machine.inject_detour(detour_steps)

    while machine.active_source == 'detour':
        _finish_active_step(machine)

    assert machine.active_source == 'coverage'
    assert machine.state is ExecutionState.READY
    assert machine.original_step is original_step

    _finish_active_step(machine)
    assert machine.state is ExecutionState.COMPLETED
