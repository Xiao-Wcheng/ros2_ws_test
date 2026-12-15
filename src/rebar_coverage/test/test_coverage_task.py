import pytest


def test_runtime_task_parameters_start_unconfigured():
    from rebar_coverage.coverage_task import CoverageParameters

    parameters = CoverageParameters()

    assert parameters.width_m == 0.0
    assert parameters.length_m == 0.0
    assert parameters.longitudinal_speed_m_s == 0.0
    assert parameters.lateral_speed_m_s == 0.0
    assert parameters.rebar_pitch_m == pytest.approx(0.15)
    assert parameters.lateral_step_rebars == 3


def test_unconfigured_task_is_rejected_before_path_generation():
    from rebar_coverage.coverage_task import (
        CoverageParameters,
        validate_coverage_parameters,
    )

    with pytest.raises(ValueError, match="width_m must be greater than zero"):
        validate_coverage_parameters(CoverageParameters())


def test_explicit_4x4_task_generates_17_steps_and_three_rebar_lateral_moves():
    from rebar_coverage.coverage_task import (
        CoverageParameters,
        build_path_from_parameters,
    )

    steps = build_path_from_parameters(
        CoverageParameters(
            width_m=4.0,
            length_m=4.0,
            longitudinal_speed_m_s=0.15,
            lateral_speed_m_s=0.10,
        )
    )

    assert len(steps) == 17
    lateral_steps = [step for step in steps if step.direction in ("+X", "-X")]
    assert len(lateral_steps) == 8
    assert all(step.rebar_count == pytest.approx(3.0) for step in lateral_steps)
    assert steps[0].distance_m == pytest.approx(4.0)
    assert steps[0].speed_m_s == pytest.approx(0.15)


def test_rebuild_preserves_received_odom():
    from rebar_coverage.coverage_task import (
        CoverageParameters,
        build_state_machine_from_parameters,
        rebuild_state_machine_preserving_odom,
    )

    old = build_state_machine_from_parameters(
        CoverageParameters(
            width_m=0.45,
            length_m=0.60,
            longitudinal_speed_m_s=0.15,
            lateral_speed_m_s=0.10,
        )
    )
    old.update_odom(0.0, 0.0, 0.0, 0.0)

    new = rebuild_state_machine_preserving_odom(
        CoverageParameters(
            width_m=4.0,
            length_m=4.0,
            longitudinal_speed_m_s=0.15,
            lateral_speed_m_s=0.10,
        ),
        old,
    )

    assert new.has_odom is True
    assert new.odom_x_m == pytest.approx(0.0)
    assert new.odom_y_m == pytest.approx(0.0)
    assert len(new.steps) == 17
