def test_direction_maps_to_chassis_motion_command():
    """Map path directions to the existing chassis command numbers."""
    from rebar_coverage.path_executor import direction_to_motion_command

    assert direction_to_motion_command("+Y") == 10
    assert direction_to_motion_command("-Y") == 11
    assert direction_to_motion_command("+X") == 8
    assert direction_to_motion_command("-X") == 9


def test_longitudinal_step_maps_to_parameter_and_motion_commands():
    """Convert a +Y step into distance, speed, and motion commands."""
    from rebar_coverage.path_executor import motion_step_to_commands
    from rebar_coverage.path_generator import MotionStep

    step = MotionStep(
        direction="+Y",
        distance_m=0.60,
        speed_m_s=0.15,
        target_x_m=0.00,
        target_y_m=0.60,
    )

    commands = motion_step_to_commands(step)

    assert commands == [
        (12, 600.0),
        (14, 150.0),
        (10, 0.0),
    ]


def test_lateral_step_maps_to_parameter_and_motion_commands():
    """Convert a +X step into rebar-count, speed, and motion commands."""
    from rebar_coverage.path_executor import motion_step_to_commands
    from rebar_coverage.path_generator import MotionStep

    step = MotionStep(
        direction="+X",
        distance_m=0.45,
        speed_m_s=0.10,
        target_x_m=0.45,
        target_y_m=0.60,
        rebar_count=3,
    )

    commands = motion_step_to_commands(step)

    assert commands == [
        (13, 3.0),
        (15, 100.0),
        (8, 0.0),
    ]


def test_target_is_reached_when_position_is_close_and_robot_is_stopped():
    """Accept a target when position is within tolerance and velocity is zero."""
    from rebar_coverage.path_executor import is_motion_step_complete
    from rebar_coverage.path_generator import MotionStep

    step = MotionStep(
        direction="+Y",
        distance_m=0.60,
        speed_m_s=0.15,
        target_x_m=0.00,
        target_y_m=0.60,
    )

    complete = is_motion_step_complete(
        step=step,
        odom_x_m=0.004,
        odom_y_m=0.596,
        velocity_x_m_s=0.0,
        velocity_y_m_s=0.0,
        position_tolerance_m=0.01,
        velocity_tolerance_m_s=0.001,
    )

    assert complete is True


def test_target_is_not_complete_while_robot_is_still_moving():
    """Do not complete a step while velocity remains above tolerance."""
    from rebar_coverage.path_executor import is_motion_step_complete
    from rebar_coverage.path_generator import MotionStep

    step = MotionStep(
        direction="+Y",
        distance_m=0.60,
        speed_m_s=0.15,
        target_x_m=0.00,
        target_y_m=0.60,
    )

    complete = is_motion_step_complete(
        step=step,
        odom_x_m=0.004,
        odom_y_m=0.596,
        velocity_x_m_s=0.0,
        velocity_y_m_s=0.02,
        position_tolerance_m=0.01,
        velocity_tolerance_m_s=0.001,
    )

    assert complete is False


def test_target_is_not_complete_when_position_is_outside_tolerance():
    """Do not complete a step when the robot stops before the target."""
    from rebar_coverage.path_executor import is_motion_step_complete
    from rebar_coverage.path_generator import MotionStep

    step = MotionStep(
        direction="+Y",
        distance_m=0.60,
        speed_m_s=0.15,
        target_x_m=0.00,
        target_y_m=0.60,
    )

    complete = is_motion_step_complete(
        step=step,
        odom_x_m=0.00,
        odom_y_m=0.58,
        velocity_x_m_s=0.0,
        velocity_y_m_s=0.0,
        position_tolerance_m=0.01,
        velocity_tolerance_m_s=0.001,
    )

    assert complete is False


def create_two_step_test_path():
    """Create a small path for state-machine tests."""
    from rebar_coverage.path_generator import MotionStep

    return [
        MotionStep(
            direction="+Y",
            distance_m=0.60,
            speed_m_s=0.15,
            target_x_m=0.00,
            target_y_m=0.60,
        ),
        MotionStep(
            direction="+X",
            distance_m=0.45,
            speed_m_s=0.10,
            target_x_m=0.45,
            target_y_m=0.60,
            rebar_count=3,
        ),
    ]


def test_state_machine_initialization_and_valid_odom():
    """Wait for odom, then become ready when starting at the origin."""
    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )

    machine = PathExecutionStateMachine(create_two_step_test_path())

    assert machine.state is ExecutionState.WAITING_FOR_ODOM
    assert machine.step_index == 0
    assert machine.command_index == 0
    assert machine.has_odom is False
    assert machine.is_completed is False

    machine.update_odom(
        odom_x_m=0.0,
        odom_y_m=0.0,
        velocity_x_m_s=0.0,
        velocity_y_m_s=0.0,
    )

    assert machine.has_odom is True
    assert machine.state is ExecutionState.READY


def test_state_machine_rejects_nonzero_start_position():
    """Enter error state when execution does not start at odom zero."""
    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )

    machine = PathExecutionStateMachine(create_two_step_test_path())

    machine.update_odom(
        odom_x_m=0.10,
        odom_y_m=0.0,
        velocity_x_m_s=0.0,
        velocity_y_m_s=0.0,
    )

    assert machine.state is ExecutionState.ERROR
    assert machine.error_message != ""


def test_state_machine_sends_one_command_per_tick():
    """Send distance, speed, and motion commands in separate ticks."""
    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )

    machine = PathExecutionStateMachine(create_two_step_test_path())

    machine.update_odom(
        odom_x_m=0.0,
        odom_y_m=0.0,
        velocity_x_m_s=0.0,
        velocity_y_m_s=0.0,
    )

    assert machine.next_command() == (12, 600.0)
    assert machine.next_command() == (14, 150.0)
    assert machine.next_command() == (10, 0.0)

    assert machine.command_index == 3
    assert machine.state is ExecutionState.WAITING_FOR_TARGET
    assert machine.next_command() is None


def test_state_machine_advances_to_next_step_after_target():
    """Advance only after the current step reaches its odom target."""
    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )

    machine = PathExecutionStateMachine(create_two_step_test_path())

    machine.update_odom(0.0, 0.0, 0.0, 0.0)

    machine.next_command()
    machine.next_command()
    machine.next_command()

    machine.update_odom(
        odom_x_m=0.0,
        odom_y_m=0.60,
        velocity_x_m_s=0.0,
        velocity_y_m_s=0.0,
    )

    assert machine.step_index == 1
    assert machine.command_index == 0
    assert machine.state is ExecutionState.READY

    assert machine.next_command() == (13, 3.0)
    assert machine.next_command() == (15, 100.0)
    assert machine.next_command() == (8, 0.0)


def test_state_machine_completes_after_final_target():
    """Enter completed state after the final step reaches its target."""
    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )

    machine = PathExecutionStateMachine(create_two_step_test_path())

    machine.update_odom(0.0, 0.0, 0.0, 0.0)

    machine.next_command()
    machine.next_command()
    machine.next_command()

    machine.update_odom(0.0, 0.60, 0.0, 0.0)

    machine.next_command()
    machine.next_command()
    machine.next_command()

    machine.update_odom(0.45, 0.60, 0.0, 0.0)

    assert machine.step_index == 2
    assert machine.state is ExecutionState.COMPLETED
    assert machine.is_completed is True
    assert machine.next_command() is None


def test_state_machine_stop_blocks_commands_and_odom_progress():
    """Stop must prevent further commands and step advancement."""
    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )

    machine = PathExecutionStateMachine(create_two_step_test_path())
    machine.update_odom(0.0, 0.0, 0.0, 0.0)

    assert machine.next_command() == (12, 600.0)

    machine.stop()

    assert machine.state is ExecutionState.STOPPED
    assert machine.next_command() is None

    machine.update_odom(0.0, 0.60, 0.0, 0.0)

    assert machine.step_index == 0
    assert machine.state is ExecutionState.STOPPED


def test_state_machine_reset_clears_execution_progress():
    """Reset must clear indices and wait for fresh odom."""
    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )

    machine = PathExecutionStateMachine(create_two_step_test_path())
    machine.update_odom(0.0, 0.0, 0.0, 0.0)

    machine.next_command()
    machine.next_command()
    machine.next_command()
    machine.update_odom(0.0, 0.60, 0.0, 0.0)

    assert machine.step_index == 1

    machine.stop()
    machine.reset()

    assert machine.state is ExecutionState.WAITING_FOR_ODOM
    assert machine.step_index == 0
    assert machine.command_index == 0
    assert machine.has_odom is False
    assert machine.is_completed is False
    assert machine.error_message == ""


def test_state_machine_can_restart_from_origin_after_reset():
    """A reset machine may restart when odom returns to zero."""
    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )

    machine = PathExecutionStateMachine(create_two_step_test_path())

    machine.update_odom(0.0, 0.0, 0.0, 0.0)
    machine.stop()
    machine.reset()

    machine.update_odom(0.0, 0.0, 0.0, 0.0)

    assert machine.state is ExecutionState.READY
    assert machine.next_command() == (12, 600.0)


def test_pause_blocks_commands_and_step_completion():
    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )
    from rebar_coverage.path_generator import MotionStep

    step = MotionStep(
        direction="+Y",
        distance_m=0.60,
        speed_m_s=0.15,
        target_x_m=0.0,
        target_y_m=0.60,
    )

    machine = PathExecutionStateMachine([step])
    machine.update_odom(0.0, 0.0, 0.0, 0.0)

    machine.next_command()
    machine.next_command()
    machine.next_command()

    assert machine.pause() is True
    assert machine.state is ExecutionState.PAUSED
    assert machine.next_command() is None

    machine.update_odom(0.0, 0.60, 0.0, 0.0)

    assert machine.step_index == 0
    assert machine.state is ExecutionState.PAUSED


def test_resume_longitudinal_step_uses_remaining_distance():
    import pytest

    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )
    from rebar_coverage.path_generator import MotionStep

    step = MotionStep(
        direction="+Y",
        distance_m=0.60,
        speed_m_s=0.15,
        target_x_m=0.0,
        target_y_m=0.60,
    )

    machine = PathExecutionStateMachine([step])
    machine.update_odom(0.0, 0.0, 0.0, 0.0)

    machine.next_command()
    machine.next_command()
    machine.next_command()

    machine.update_odom(0.0, 0.20, 0.0, 0.0)

    assert machine.pause() is True

    # 暂停期间仍记录最终停止位置，但不推进步骤。
    machine.update_odom(0.0, 0.20, 0.0, 0.0)

    assert machine.resume() is True
    assert machine.state is ExecutionState.READY

    cmd, value = machine.next_command()
    assert cmd == 12
    assert value == pytest.approx(400.0)

    assert machine.next_command() == (14, 150.0)
    assert machine.next_command() == (10, 0.0)


def test_resume_lateral_step_uses_fractional_rebar_count():
    import pytest

    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )
    from rebar_coverage.path_generator import MotionStep

    step = MotionStep(
        direction="+X",
        distance_m=0.45,
        speed_m_s=0.10,
        target_x_m=0.45,
        target_y_m=0.0,
        rebar_count=3,
    )

    machine = PathExecutionStateMachine(
        [step],
        rebar_pitch_m=0.15,
    )
    machine.update_odom(0.0, 0.0, 0.0, 0.0)

    machine.next_command()
    machine.next_command()
    machine.next_command()

    stopped_x_m = 0.03666666666666667
    machine.update_odom(stopped_x_m, 0.0, 0.0, 0.0)

    assert machine.pause() is True
    machine.update_odom(stopped_x_m, 0.0, 0.0, 0.0)

    assert machine.resume() is True
    assert machine.state is ExecutionState.READY

    cmd, value = machine.next_command()

    expected_remaining_rebars = (
        0.45 - stopped_x_m
    ) / 0.15

    assert cmd == 13
    assert value == pytest.approx(expected_remaining_rebars)

    assert machine.next_command() == (15, 100.0)
    assert machine.next_command() == (8, 0.0)


def test_resumed_step_can_reach_completion():
    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )
    from rebar_coverage.path_generator import MotionStep

    step = MotionStep(
        direction="+Y",
        distance_m=0.60,
        speed_m_s=0.15,
        target_x_m=0.0,
        target_y_m=0.60,
    )

    machine = PathExecutionStateMachine([step])
    machine.update_odom(0.0, 0.0, 0.0, 0.0)

    machine.next_command()
    machine.next_command()
    machine.next_command()

    machine.update_odom(0.0, 0.25, 0.0, 0.0)
    machine.pause()
    machine.update_odom(0.0, 0.25, 0.0, 0.0)

    assert machine.resume() is True

    machine.next_command()
    machine.next_command()
    machine.next_command()

    machine.update_odom(0.0, 0.60, 0.0, 0.0)

    assert machine.state is ExecutionState.COMPLETED


def test_resume_is_rejected_when_task_is_not_paused():
    from rebar_coverage.path_executor import (
        PathExecutionStateMachine,
    )
    from rebar_coverage.path_generator import MotionStep

    step = MotionStep(
        direction="+Y",
        distance_m=0.60,
        speed_m_s=0.15,
        target_x_m=0.0,
        target_y_m=0.60,
    )

    machine = PathExecutionStateMachine([step])
    machine.update_odom(0.0, 0.0, 0.0, 0.0)

    assert machine.resume() is False


def _complete_active_step(machine, x, y):
    machine.next_command()
    machine.next_command()
    machine.next_command()
    machine.update_odom(x, y, 0.0, 0.0)


def test_detour_queue_returns_to_unfinished_original_step():
    """Finish a temporary route, then continue the preserved coverage target."""
    import pytest

    from rebar_coverage.path_executor import (
        ExecutionState,
        PathExecutionStateMachine,
    )
    from rebar_coverage.path_generator import MotionStep

    original = MotionStep('+Y', 2.0, 0.2, 0.0, 2.0)
    machine = PathExecutionStateMachine([original], rebar_pitch_m=0.15)
    machine.update_odom(0.0, 0.0, 0.0, 0.0)
    machine.next_command()
    machine.next_command()
    machine.next_command()
    machine.update_odom(0.0, 0.5, 0.0, 0.0)
    assert machine.pause() is True

    detour = [
        MotionStep('+X', 0.6, 0.1, 0.6, 0.5, 4.0),
        MotionStep('+Y', 1.0, 0.2, 0.6, 1.5),
        MotionStep('-X', 0.6, 0.1, 0.0, 1.5, 4.0),
    ]
    assert machine.inject_detour(detour) is True
    assert machine.active_source == 'detour'

    _complete_active_step(machine, 0.6, 0.5)
    _complete_active_step(machine, 0.6, 1.5)
    _complete_active_step(machine, 0.0, 1.5)

    assert machine.active_source == 'coverage'
    assert machine.step_index == 0
    assert machine.state is ExecutionState.READY
    assert machine.next_command() == pytest.approx((12, 500.0))
    assert machine.next_command() == (14, 200.0)
    assert machine.next_command() == (10, 0.0)


def test_second_obstacle_replaces_only_unfinished_detour():
    """A replan replaces temporary steps without losing the original target."""
    from rebar_coverage.path_executor import PathExecutionStateMachine
    from rebar_coverage.path_generator import MotionStep

    original = MotionStep('+Y', 2.0, 0.2, 0.0, 2.0)
    machine = PathExecutionStateMachine([original])
    machine.update_odom(0.0, 0.0, 0.0, 0.0)
    machine.next_command()
    machine.next_command()
    machine.next_command()
    machine.update_odom(0.0, 0.4, 0.0, 0.0)
    machine.pause()

    first = [MotionStep('+X', 0.5, 0.1, 0.5, 0.4, 0.0)]
    assert machine.inject_detour(first) is True
    machine.next_command()
    machine.next_command()
    machine.next_command()
    machine.update_odom(0.2, 0.4, 0.0, 0.0)
    machine.pause()

    replacement = [
        MotionStep('-Y', 0.3, 0.1, 0.2, 0.1),
        MotionStep('+X', 0.8, 0.1, 1.0, 0.1, 0.0),
    ]
    assert machine.inject_detour(replacement) is True

    assert machine.detour_steps == replacement
    assert machine.active_step == replacement[0]
    assert machine.original_step == original
    assert machine.step_index == 0


def test_reset_clears_temporary_detour_queue():
    from rebar_coverage.path_executor import PathExecutionStateMachine
    from rebar_coverage.path_generator import MotionStep

    original = MotionStep('+Y', 1.0, 0.2, 0.0, 1.0)
    machine = PathExecutionStateMachine([original])
    machine.update_odom(0.0, 0.0, 0.0, 0.0)
    machine.pause()
    machine.inject_detour([MotionStep('+X', 0.5, 0.1, 0.5, 0.0, 0.0)])

    machine.reset()

    assert machine.detour_steps == []
    assert machine.active_source == 'coverage'


def test_waypoints_convert_to_axis_motion_steps_with_fractional_pitch():
    import pytest

    from rebar_coverage.path_executor import waypoints_to_motion_steps

    steps = waypoints_to_motion_steps(
        waypoints=[(0.0, 0.5), (0.45, 0.5), (0.45, 1.2)],
        longitudinal_speed_m_s=0.2,
        lateral_speed_m_s=0.1,
        rebar_pitch_m=0.2,
    )

    assert [step.direction for step in steps] == ['+X', '+Y']
    assert steps[0].rebar_count == pytest.approx(2.25)
    assert steps[0].target_x_m == pytest.approx(0.45)
    assert steps[1].distance_m == pytest.approx(0.7)


def test_diagonal_detour_waypoint_is_rejected():
    import pytest

    from rebar_coverage.path_executor import waypoints_to_motion_steps

    with pytest.raises(ValueError, match='axis-aligned'):
        waypoints_to_motion_steps(
            waypoints=[(0.0, 0.0), (0.5, 0.5)],
            longitudinal_speed_m_s=0.2,
            lateral_speed_m_s=0.1,
            rebar_pitch_m=0.15,
        )


def test_direction_yaw_is_only_for_route_visualization():
    import math

    from rebar_coverage.path_executor import direction_to_yaw

    assert direction_to_yaw('+X') == 0.0
    assert direction_to_yaw('-X') == math.pi
    assert direction_to_yaw('+Y') == math.pi / 2.0
    assert direction_to_yaw('-Y') == -math.pi / 2.0
