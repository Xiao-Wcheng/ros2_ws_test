"""Pure coverage-task configuration and path construction helpers."""

from dataclasses import dataclass
from typing import List

from rebar_coverage.path_executor import PathExecutionStateMachine
from rebar_coverage.path_generator import MotionStep, generate_serpentine_path


@dataclass(frozen=True)
class CoverageParameters:
    """
    Store coverage-task parameters.

    The four operator task inputs intentionally start at zero so a production
    node cannot silently run a leftover test task. Simulation/demo YAML files
    may provide explicit non-zero values.
    """

    width_m: float = 0.0
    length_m: float = 0.0
    rebar_pitch_m: float = 0.15
    lateral_step_rebars: int = 3
    longitudinal_speed_m_s: float = 0.0
    lateral_speed_m_s: float = 0.0
    start_longitudinal_direction: str = "+Y"
    position_tolerance_m: float = 0.01
    velocity_tolerance_m_s: float = 0.001


TASK_INPUT_PARAMETER_NAMES = (
    "width_m",
    "length_m",
    "longitudinal_speed_m_s",
    "lateral_speed_m_s",
)


def validate_coverage_parameters(parameters: CoverageParameters) -> None:
    """Reject coverage parameters that cannot form a valid task."""
    positive_values = {
        "width_m": parameters.width_m,
        "length_m": parameters.length_m,
        "rebar_pitch_m": parameters.rebar_pitch_m,
        "longitudinal_speed_m_s": parameters.longitudinal_speed_m_s,
        "lateral_speed_m_s": parameters.lateral_speed_m_s,
        "position_tolerance_m": parameters.position_tolerance_m,
        "velocity_tolerance_m_s": parameters.velocity_tolerance_m_s,
    }

    for name, value in positive_values.items():
        if value <= 0.0:
            raise ValueError(f"{name} must be greater than zero")

    if parameters.lateral_step_rebars <= 0:
        raise ValueError("lateral_step_rebars must be greater than zero")

    if parameters.start_longitudinal_direction not in ("+Y", "-Y"):
        raise ValueError(
            "start_longitudinal_direction must be '+Y' or '-Y'"
        )


def build_path_from_parameters(
    parameters: CoverageParameters,
) -> List[MotionStep]:
    """Validate parameters and build their serpentine path."""
    validate_coverage_parameters(parameters)
    return generate_serpentine_path(
        width_m=parameters.width_m,
        length_m=parameters.length_m,
        rebar_pitch_m=parameters.rebar_pitch_m,
        lateral_step_rebars=parameters.lateral_step_rebars,
        longitudinal_speed_m_s=parameters.longitudinal_speed_m_s,
        lateral_speed_m_s=parameters.lateral_speed_m_s,
        start_longitudinal_direction=parameters.start_longitudinal_direction,
    )


def build_state_machine_from_parameters(
    parameters: CoverageParameters,
) -> PathExecutionStateMachine:
    """Build a state machine using all coverage parameters."""
    return PathExecutionStateMachine(
        build_path_from_parameters(parameters),
        position_tolerance_m=parameters.position_tolerance_m,
        velocity_tolerance_m_s=parameters.velocity_tolerance_m_s,
        rebar_pitch_m=parameters.rebar_pitch_m,
    )


def rebuild_state_machine_preserving_odom(
    parameters: CoverageParameters,
    previous_machine: PathExecutionStateMachine,
) -> PathExecutionStateMachine:
    """Rebuild a coverage task while keeping the latest odometry."""
    machine = build_state_machine_from_parameters(parameters)
    if previous_machine.has_odom:
        machine.update_odom(
            odom_x_m=previous_machine.odom_x_m,
            odom_y_m=previous_machine.odom_y_m,
            velocity_x_m_s=previous_machine.velocity_x_m_s,
            velocity_y_m_s=previous_machine.velocity_y_m_s,
        )
    return machine
