import pytest

from robot_navigation.geometry import (
    FootprintBounds,
    obstacle_in_swept_corridor,
)


@pytest.fixture
def footprint():
    return FootprintBounds(
        x_min=-0.4,
        x_max=0.8,
        y_min=-0.3,
        y_max=0.3,
    )


@pytest.mark.parametrize(
    ('direction', 'obstacle', 'expected'),
    [
        ('+X', (1.4, 0.0), True),
        ('+X', (-0.6, 0.0), False),
        ('-X', (-1.2, 0.0), True),
        ('-X', (1.0, 0.0), False),
        ('+Y', (0.0, 1.0), True),
        ('+Y', (0.0, -0.5), False),
        ('-Y', (0.0, -1.0), True),
        ('-Y', (0.0, 0.5), False),
    ],
)
def test_swept_corridor_checks_all_four_chassis_directions(
    footprint,
    direction,
    obstacle,
    expected,
):
    result = obstacle_in_swept_corridor(
        obstacles=[obstacle],
        base_x=0.0,
        base_y=0.0,
        direction=direction,
        travel_distance_m=1.0,
        footprint=footprint,
    )

    assert result is expected


def test_footprint_expansion_preserves_asymmetry():
    footprint = FootprintBounds(-0.4, 0.8, -0.3, 0.3)

    expanded = footprint.expanded(0.2)

    assert (expanded.x_min, expanded.x_max) == pytest.approx((-0.6, 1.0))
    assert (expanded.y_min, expanded.y_max) == pytest.approx((-0.5, 0.5))


def test_invalid_direction_is_rejected(footprint):
    with pytest.raises(ValueError, match='direction'):
        obstacle_in_swept_corridor(
            obstacles=[],
            base_x=0.0,
            base_y=0.0,
            direction='diagonal',
            travel_distance_m=1.0,
            footprint=footprint,
        )


def test_directional_clearance_uses_front_face_and_ignores_side_and_rear():
    from robot_navigation.geometry import directional_obstacle_clearance

    footprint = FootprintBounds(-0.4, 0.8, -0.3, 0.3)
    clearance = directional_obstacle_clearance(
        obstacles=[
            (0.0, 1.10),   # valid: 0.80 m ahead of +Y front face
            (1.2, 0.70),   # outside lateral footprint
            (0.0, -1.00),  # behind robot
            (0.1, 1.40),   # valid but farther
        ],
        base_x=0.0,
        base_y=0.0,
        direction='+Y',
        footprint=footprint,
    )

    assert clearance == pytest.approx(0.80)


@pytest.mark.parametrize(
    ('direction', 'obstacle', 'expected'),
    [
        ('+X', (1.30, 0.0), 0.50),
        ('-X', (-0.90, 0.0), 0.50),
        ('+Y', (0.0, 0.95), 0.65),
        ('-Y', (0.0, -0.85), 0.55),
    ],
)
def test_directional_clearance_supports_all_chassis_directions(
    direction, obstacle, expected
):
    from robot_navigation.geometry import directional_obstacle_clearance

    footprint = FootprintBounds(-0.4, 0.8, -0.3, 0.3)
    clearance = directional_obstacle_clearance(
        obstacles=[obstacle],
        base_x=0.0,
        base_y=0.0,
        direction=direction,
        footprint=footprint,
    )
    assert clearance == pytest.approx(expected)


def test_directional_clearance_reports_overlap_as_non_positive():
    from robot_navigation.geometry import directional_obstacle_clearance

    footprint = FootprintBounds(-0.4, 0.8, -0.3, 0.3)
    clearance = directional_obstacle_clearance(
        obstacles=[(0.0, 0.20)],
        base_x=0.0,
        base_y=0.0,
        direction='+Y',
        footprint=footprint,
    )
    assert clearance == pytest.approx(-0.10)


def test_stopping_lookahead_is_at_least_configured_minimum():
    from robot_navigation.geometry import stopping_lookahead_distance

    lookahead = stopping_lookahead_distance(
        speed_m_s=0.15,
        minimum_lookahead_m=0.60,
        reaction_time_s=0.25,
        deceleration_m_s2=0.40,
        stop_buffer_m=0.15,
    )
    assert lookahead == pytest.approx(0.60)


def test_stopping_lookahead_grows_with_speed():
    from robot_navigation.geometry import stopping_lookahead_distance

    lookahead = stopping_lookahead_distance(
        speed_m_s=1.0,
        minimum_lookahead_m=0.20,
        reaction_time_s=0.25,
        deceleration_m_s2=0.50,
        stop_buffer_m=0.10,
    )
    assert lookahead == pytest.approx(1.35)


def test_real_planning_footprint_stops_for_front_red_point_before_contact():
    from robot_navigation.geometry import directional_obstacle_clearance
    """A front LaserScan hit must enter the +Y stop envelope before contact."""
    footprint = FootprintBounds(
        -0.4379 - 0.20,
        0.8447 + 0.20,
        -0.4325 - 0.20,
        0.4325 + 0.20,
    )
    clearance = directional_obstacle_clearance(
        obstacles=((0.0, 1.10),),
        base_x=0.0,
        base_y=0.0,
        direction='+Y',
        footprint=footprint,
    )
    assert clearance == pytest.approx(1.10 - footprint.y_max)
    assert clearance < 0.60


def test_real_planning_footprint_ignores_red_point_outside_lateral_sweep():
    from robot_navigation.geometry import directional_obstacle_clearance
    """A red point beside the asymmetric footprint must not false-stop +Y."""
    footprint = FootprintBounds(
        -0.4379 - 0.20,
        0.8447 + 0.20,
        -0.4325 - 0.20,
        0.4325 + 0.20,
    )
    assert directional_obstacle_clearance(
        obstacles=((1.20, 0.80),),
        base_x=0.0,
        base_y=0.0,
        direction='+Y',
        footprint=footprint,
    ) is None
