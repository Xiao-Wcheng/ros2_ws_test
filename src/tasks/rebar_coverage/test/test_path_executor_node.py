import pytest


def test_default_path_matches_small_simulation_area():
    """Build the fixed 0.9 m by 0.6 m simulation path."""
    from rebar_coverage.coverage_task import (
        CoverageParameters,
        build_path_from_parameters,
    )

    steps = build_path_from_parameters(
        CoverageParameters(
            width_m=0.90,
            length_m=0.60,
            longitudinal_speed_m_s=0.15,
            lateral_speed_m_s=0.10,
        )
    )

    assert len(steps) == 5
    assert [step.direction for step in steps] == [
        "+Y",
        "+X",
        "-Y",
        "+X",
        "+Y",
    ]

    assert [step.target_x_m for step in steps] == pytest.approx([
        0.00,
        0.45,
        0.45,
        0.90,
        0.90,
    ])

    assert [step.target_y_m for step in steps] == pytest.approx([
        0.60,
        0.60,
        0.00,
        0.00,
        0.60,
    ])


def test_default_path_produces_expected_chassis_commands():
    """Convert all default path steps into existing chassis commands."""
    from rebar_coverage.coverage_task import (
        CoverageParameters,
        build_path_from_parameters,
    )
    from rebar_coverage.path_executor import motion_step_to_commands

    steps = build_path_from_parameters(
        CoverageParameters(
            width_m=0.90,
            length_m=0.60,
            longitudinal_speed_m_s=0.15,
            lateral_speed_m_s=0.10,
        )
    )
    command_groups = [motion_step_to_commands(step) for step in steps]

    assert command_groups == [
        [(12, 600.0), (14, 150.0), (10, 0.0)],
        [(13, 3.0), (15, 100.0), (8, 0.0)],
        [(12, 600.0), (14, 150.0), (11, 0.0)],
        [(13, 3.0), (15, 100.0), (8, 0.0)],
        [(12, 600.0), (14, 150.0), (10, 0.0)],
    ]


def test_default_coverage_parameters_are_unconfigured():
    """Require live area and speed inputs before automatic start."""
    from rebar_coverage.coverage_task import CoverageParameters

    parameters = CoverageParameters()

    assert parameters.width_m == pytest.approx(0.0)
    assert parameters.length_m == pytest.approx(0.0)
    assert parameters.rebar_pitch_m == pytest.approx(0.15)
    assert parameters.lateral_step_rebars == 3
    assert parameters.longitudinal_speed_m_s == pytest.approx(0.0)
    assert parameters.lateral_speed_m_s == pytest.approx(0.0)
    assert parameters.start_longitudinal_direction == "+Y"
    assert parameters.position_tolerance_m == pytest.approx(0.01)
    assert parameters.velocity_tolerance_m_s == pytest.approx(
        0.001
    )


def test_build_path_from_custom_parameters():
    """Build a path using values other than the defaults."""
    from rebar_coverage.coverage_task import (
        CoverageParameters,
        build_path_from_parameters,
    )

    parameters = CoverageParameters(
        width_m=0.20,
        length_m=0.30,
        rebar_pitch_m=0.10,
        lateral_step_rebars=2,
        longitudinal_speed_m_s=0.05,
        lateral_speed_m_s=0.04,
        start_longitudinal_direction="+Y",
        position_tolerance_m=0.02,
        velocity_tolerance_m_s=0.002,
    )

    steps = build_path_from_parameters(parameters)

    assert len(steps) == 3
    assert [step.direction for step in steps] == [
        "+Y",
        "+X",
        "-Y",
    ]

    assert [step.target_x_m for step in steps] == pytest.approx([
        0.00,
        0.20,
        0.20,
    ])

    assert [step.target_y_m for step in steps] == pytest.approx([
        0.30,
        0.30,
        0.00,
    ])

    assert steps[0].speed_m_s == pytest.approx(0.05)
    assert steps[1].speed_m_s == pytest.approx(0.04)
    assert steps[1].rebar_count == 2


@pytest.mark.parametrize(
    "field_name",
    [
        "width_m",
        "length_m",
        "rebar_pitch_m",
        "longitudinal_speed_m_s",
        "lateral_speed_m_s",
        "position_tolerance_m",
        "velocity_tolerance_m_s",
    ],
)
def test_validation_rejects_non_positive_float_parameters(
    field_name,
):
    """Reject zero values for all positive float parameters."""
    from dataclasses import replace

    from rebar_coverage.coverage_task import (
        CoverageParameters,
        validate_coverage_parameters,
    )

    parameters = replace(
        CoverageParameters(
            width_m=0.90,
            length_m=0.60,
            longitudinal_speed_m_s=0.15,
            lateral_speed_m_s=0.10,
        ),
        **{field_name: 0.0},
    )

    with pytest.raises(
        ValueError,
        match=f"{field_name} must be greater than zero",
    ):
        validate_coverage_parameters(parameters)


def test_validation_rejects_non_positive_lateral_step():
    """Require at least one rebar in every lateral step."""
    from rebar_coverage.coverage_task import (
        CoverageParameters,
        validate_coverage_parameters,
    )

    parameters = CoverageParameters(
        width_m=0.90,
        length_m=0.60,
        longitudinal_speed_m_s=0.15,
        lateral_speed_m_s=0.10,
        lateral_step_rebars=0,
    )

    with pytest.raises(
        ValueError,
        match=(
            "lateral_step_rebars must be greater than zero"
        ),
    ):
        validate_coverage_parameters(parameters)


def test_validation_rejects_invalid_start_direction():
    """Allow only positive or negative longitudinal Y motion."""
    from rebar_coverage.coverage_task import (
        CoverageParameters,
        validate_coverage_parameters,
    )

    parameters = CoverageParameters(
        width_m=0.90,
        length_m=0.60,
        longitudinal_speed_m_s=0.15,
        lateral_speed_m_s=0.10,
        start_longitudinal_direction="+X",
    )

    with pytest.raises(
        ValueError,
        match=(
            r"start_longitudinal_direction must be "
            r"'\+Y' or '-Y'"
        ),
    ):
        validate_coverage_parameters(parameters)


def test_rebuild_state_machine_preserves_odom_and_uses_new_area():
    """Rebuild a READY task from changed area parameters before start."""
    import pytest

    from rebar_coverage.coverage_task import (
        CoverageParameters,
        build_state_machine_from_parameters,
        rebuild_state_machine_preserving_odom,
    )

    old_machine = build_state_machine_from_parameters(
        CoverageParameters(
            width_m=0.90,
            length_m=0.60,
            longitudinal_speed_m_s=0.15,
            lateral_speed_m_s=0.10,
        )
    )
    old_machine.update_odom(0.0, 0.0, 0.0, 0.0)

    new_machine = rebuild_state_machine_preserving_odom(
        CoverageParameters(
            width_m=4.0,
            length_m=4.0,
            longitudinal_speed_m_s=0.15,
            lateral_speed_m_s=0.10,
        ),
        old_machine,
    )

    assert new_machine.has_odom is True
    assert new_machine.odom_x_m == pytest.approx(0.0)
    assert new_machine.odom_y_m == pytest.approx(0.0)
    assert len(new_machine.steps) == 17
    assert new_machine.steps[-1].target_x_m == pytest.approx(3.60)


def test_start_callback_opens_command_gate_when_ready():
    """Allow command publication only after a valid start call."""
    from std_srvs.srv import Trigger

    from rebar_coverage.path_executor import ExecutionState
    from rebar_coverage.path_executor_node import PathExecutorNode

    events = []

    class FakeMachine:
        has_odom = True
        state = ExecutionState.READY
        error_message = ""

    class FakeNode:
        reset_in_progress = False
        pause_in_progress = False
        coverage_started = False
        task_initialized = False
        require_arm_home = False
        arm_in_home = True
        last_reported_state = ExecutionState.READY
        machine = FakeMachine()

        def refresh_coverage_task_from_parameters(self):
            events.append("refresh_task")
            return True, ""

        def report_state_change(self):
            events.append("report_state")

    node = FakeNode()
    response = Trigger.Response()

    result = PathExecutorNode.coverage_start_callback(
        node,
        Trigger.Request(),
        response,
    )

    assert result.success is True
    assert result.message == "Coverage task started."
    assert node.coverage_started is True
    assert node.last_reported_state is None
    assert events == ["refresh_task", "report_state"]


def test_start_callback_rejects_missing_odom():
    """Reject start requests until odometry has been received."""
    from std_srvs.srv import Trigger

    from rebar_coverage.path_executor import ExecutionState
    from rebar_coverage.path_executor_node import PathExecutorNode

    class FakeMachine:
        has_odom = False
        state = ExecutionState.WAITING_FOR_ODOM
        error_message = ""

    class FakeNode:
        reset_in_progress = False
        pause_in_progress = False
        coverage_started = False
        task_initialized = False
        require_arm_home = False
        arm_in_home = True
        machine = FakeMachine()

        def refresh_coverage_task_from_parameters(self):
            return True, ""

    response = Trigger.Response()

    result = PathExecutorNode.coverage_start_callback(
        FakeNode(),
        Trigger.Request(),
        response,
    )

    assert result.success is False
    assert result.message == "Waiting for /odom at the origin."


def test_command_timer_is_blocked_before_manual_start():
    """Do not request or publish commands before manual start."""
    from rebar_coverage.path_executor_node import PathExecutorNode

    events = []

    class FakeMachine:
        def next_command(self):
            events.append("next_command")
            return (12, 300.0)

    class FakeNode:
        reset_in_progress = False
        coverage_started = False
        machine = FakeMachine()

    PathExecutorNode.command_timer_callback(FakeNode())

    assert events == []


def test_executor_node_exposes_main_function():
    """Expose a ROS 2 console entry function."""
    from rebar_coverage.path_executor_node import main

    assert callable(main)


def test_main_stops_motion_before_ros_shutdown(monkeypatch):
    """Keep ROS valid long enough to stop motion on Ctrl+C."""
    from rclpy.signals import SignalHandlerOptions

    import rebar_coverage.path_executor_node as module

    events = []

    class FakeLogger:
        def info(self, _message):
            events.append("keyboard_interrupt")

    class FakeNode:
        def get_logger(self):
            return FakeLogger()

        def stop_simulation_before_shutdown(self):
            events.append("stop_simulation")

        def destroy_node(self):
            events.append("destroy_node")

    def fake_init(*, args=None, signal_handler_options=None):
        events.append(("init", signal_handler_options))

    def fake_spin(_node):
        events.append("spin")
        raise KeyboardInterrupt

    def fake_shutdown():
        events.append("shutdown")

    monkeypatch.setattr(module, "PathExecutorNode", FakeNode)
    monkeypatch.setattr(module.rclpy, "init", fake_init)
    monkeypatch.setattr(module.rclpy, "spin", fake_spin)
    monkeypatch.setattr(module.rclpy, "ok", lambda: True)
    monkeypatch.setattr(module.rclpy, "shutdown", fake_shutdown)

    module.main(args=["--test"])

    assert events == [
        ("init", SignalHandlerOptions.NO),
        "spin",
        "keyboard_interrupt",
        "stop_simulation",
        "destroy_node",
        "shutdown",
    ]


def test_state_machine_uses_configured_pitch_for_resume():
    """Use the YAML rebar pitch when resuming lateral motion."""
    from rebar_coverage.coverage_task import (
        CoverageParameters,
        build_state_machine_from_parameters,
    )

    parameters = CoverageParameters(
        width_m=0.40,
        length_m=0.30,
        rebar_pitch_m=0.20,
        lateral_step_rebars=2,
        longitudinal_speed_m_s=0.15,
        lateral_speed_m_s=0.10,
        start_longitudinal_direction="+Y",
        position_tolerance_m=0.01,
        velocity_tolerance_m_s=0.001,
    )

    machine = build_state_machine_from_parameters(
        parameters
    )

    assert machine.rebar_pitch_m == pytest.approx(0.20)

    machine.update_odom(0.0, 0.0, 0.0, 0.0)

    machine.next_command()
    machine.next_command()
    machine.next_command()

    machine.update_odom(0.0, 0.30, 0.0, 0.0)

    machine.next_command()
    machine.next_command()
    machine.next_command()

    machine.update_odom(0.10, 0.30, 0.0, 0.0)

    assert machine.pause() is True

    machine.update_odom(0.10, 0.30, 0.0, 0.0)

    assert machine.resume() is True

    cmd, value = machine.next_command()

    assert cmd == 13
    assert value == pytest.approx(
        (0.40 - 0.10) / 0.20
    )
