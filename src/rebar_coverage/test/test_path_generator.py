def test_motion_step_stores_planned_motion():
    """Store one planned movement and its target."""
    from rebar_coverage.path_generator import MotionStep

    step = MotionStep(
        direction="+Y",
        distance_m=0.6,
        speed_m_s=0.15,
        target_x_m=0.0,
        target_y_m=0.6,
    )

    assert step.direction == "+Y"
    assert step.distance_m == 0.6
    assert step.speed_m_s == 0.15
    assert step.target_x_m == 0.0
    assert step.target_y_m == 0.6
    assert step.rebar_count == 0


def test_generate_basic_serpentine_path():
    """Generate five steps for a 0.9 m by 0.6 m work area."""
    import pytest

    from rebar_coverage.path_generator import generate_serpentine_path

    steps = generate_serpentine_path(
        width_m=0.9,
        length_m=0.6,
        rebar_pitch_m=0.15,
        lateral_step_rebars=3,
        longitudinal_speed_m_s=0.15,
        lateral_speed_m_s=0.10,
        start_longitudinal_direction="+Y",
    )

    assert len(steps) == 5
    assert [step.direction for step in steps] == [
        "+Y",
        "+X",
        "-Y",
        "+X",
        "+Y",
    ]

    assert [step.distance_m for step in steps] == pytest.approx([
        0.60,
        0.45,
        0.60,
        0.45,
        0.60,
    ])

    assert [step.speed_m_s for step in steps] == pytest.approx([
        0.15,
        0.10,
        0.15,
        0.10,
        0.15,
    ])

    assert [
        step.target_x_m for step in steps
    ] == pytest.approx([
        0.00,
        0.45,
        0.45,
        0.90,
        0.90,
    ])

    assert [
        step.target_y_m for step in steps
    ] == pytest.approx([
        0.60,
        0.60,
        0.00,
        0.00,
        0.60,
    ])

    assert [step.rebar_count for step in steps] == [
        0,
        3,
        0,
        3,
        0,
    ]


def test_generate_path_stops_before_incomplete_lateral_group():
    """Stop at the last complete three-rebar lateral group."""
    import pytest

    from rebar_coverage.path_generator import generate_serpentine_path

    steps = generate_serpentine_path(
        width_m=0.75,
        length_m=0.60,
        rebar_pitch_m=0.15,
        lateral_step_rebars=3,
        longitudinal_speed_m_s=0.15,
        lateral_speed_m_s=0.10,
        start_longitudinal_direction="+Y",
    )

    assert len(steps) == 3
    assert [step.direction for step in steps] == [
        "+Y",
        "+X",
        "-Y",
    ]
    assert [step.distance_m for step in steps] == pytest.approx([
        0.60, 0.45, 0.60,
    ])
    assert steps[-1].target_x_m == pytest.approx(0.45)
    assert steps[1].rebar_count == 3


def test_generate_path_starting_in_negative_y_direction():
    """Start at the upper-left corner and move along -Y first."""
    import pytest

    from rebar_coverage.path_generator import generate_serpentine_path

    steps = generate_serpentine_path(
        width_m=0.90,
        length_m=0.60,
        rebar_pitch_m=0.15,
        lateral_step_rebars=3,
        longitudinal_speed_m_s=0.15,
        lateral_speed_m_s=0.10,
        start_longitudinal_direction="-Y",
    )

    assert len(steps) == 5

    assert [step.direction for step in steps] == [
        "-Y",
        "+X",
        "+Y",
        "+X",
        "-Y",
    ]

    assert [step.distance_m for step in steps] == pytest.approx([
        0.60,
        0.45,
        0.60,
        0.45,
        0.60,
    ])

    assert [step.target_x_m for step in steps] == pytest.approx([
        0.00,
        0.45,
        0.45,
        0.90,
        0.90,
    ])

    assert [step.target_y_m for step in steps] == pytest.approx([
        0.00,
        0.00,
        0.60,
        0.60,
        0.00,
    ])

    assert [step.rebar_count for step in steps] == [
        0,
        3,
        0,
        3,
        0,
    ]


def test_final_lateral_step_never_uses_fractional_rebar_count():
    """Do not create a partial CMD13 at a non-aligned boundary."""
    import pytest

    from rebar_coverage.path_executor import (
        motion_step_to_commands,
    )
    from rebar_coverage.path_generator import (
        generate_serpentine_path,
    )

    steps = generate_serpentine_path(
        width_m=0.50,
        length_m=0.30,
        rebar_pitch_m=0.15,
        lateral_step_rebars=3,
        longitudinal_speed_m_s=0.15,
        lateral_speed_m_s=0.10,
        start_longitudinal_direction="+Y",
    )

    lateral_steps = [
        step
        for step in steps
        if step.direction == "+X"
    ]

    assert len(lateral_steps) == 1
    assert lateral_steps[0].distance_m == pytest.approx(0.45)
    assert lateral_steps[0].rebar_count == pytest.approx(3.0)
    assert lateral_steps[0].target_x_m == pytest.approx(0.45)

    final_commands = motion_step_to_commands(lateral_steps[0])
    assert final_commands[0] == (13, 3.0)


def test_four_by_four_area_uses_only_full_three_rebar_lateral_steps():
    """Cover a 4 m width without issuing a fractional final CMD13."""
    import pytest

    from rebar_coverage.path_generator import generate_serpentine_path

    steps = generate_serpentine_path(
        width_m=4.0,
        length_m=4.0,
        rebar_pitch_m=0.15,
        lateral_step_rebars=3,
        longitudinal_speed_m_s=0.15,
        lateral_speed_m_s=0.10,
        start_longitudinal_direction="+Y",
    )

    longitudinal = [s for s in steps if s.direction in ("+Y", "-Y")]
    lateral = [s for s in steps if s.direction == "+X"]

    assert len(steps) == 17
    assert len(longitudinal) == 9
    assert len(lateral) == 8
    assert all(s.distance_m == pytest.approx(4.0) for s in longitudinal)
    assert all(s.distance_m == pytest.approx(0.45) for s in lateral)
    assert all(s.rebar_count == pytest.approx(3.0) for s in lateral)
    assert steps[-1].target_x_m == pytest.approx(3.60)
    assert max(s.target_x_m for s in steps) <= 4.0
