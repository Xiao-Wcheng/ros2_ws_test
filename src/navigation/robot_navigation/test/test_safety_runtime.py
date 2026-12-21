"""Pure regression tests for runtime scan safety decisions."""

import pytest

from robot_navigation.geometry import FootprintBounds
from robot_navigation.safety import (
    assess_directional_hazard,
    select_motion_direction,
)


FOOTPRINT = FootprintBounds(-0.6379, 1.0447, -0.6325, 0.6325)


def test_velocity_direction_overrides_stale_segment_direction():
    assert select_motion_direction(
        velocity_x_m_s=0.0,
        velocity_y_m_s=0.15,
        velocity_tolerance_m_s=0.005,
        commanded_direction='+Y',
        segment_direction='+X',
    ) == '+Y'


def test_last_chassis_command_is_used_while_paused_to_keep_obstacle_blocked():
    assert select_motion_direction(
        velocity_x_m_s=0.0,
        velocity_y_m_s=0.0,
        velocity_tolerance_m_s=0.005,
        commanded_direction='+Y',
        segment_direction=None,
    ) == '+Y'


def test_base_frame_red_points_trigger_before_physical_collision():
    # Test-obstacle front surface in robot coordinates while approaching +Y.
    # The expanded footprint front is y=+0.6325, so a point at y=1.15 leaves
    # only 0.5175 m clearance and must trip the 0.60 m minimum stop envelope.
    assessment = assess_directional_hazard(
        obstacles_base=((0.0, 1.15), (0.10, 1.15), (-0.10, 1.15)),
        direction='+Y',
        footprint=FOOTPRINT,
        speed_m_s=0.15,
        minimum_lookahead_m=0.60,
        reaction_time_s=0.25,
        deceleration_m_s2=0.40,
        stop_buffer_m=0.15,
    )
    assert assessment.hazard
    assert assessment.clearance_m == pytest.approx(0.5175)
    assert assessment.lookahead_m == pytest.approx(0.60)


def test_side_obstacle_does_not_false_stop_longitudinal_motion():
    assessment = assess_directional_hazard(
        obstacles_base=((1.30, 0.50),),
        direction='+Y',
        footprint=FOOTPRINT,
        speed_m_s=0.15,
        minimum_lookahead_m=0.60,
        reaction_time_s=0.25,
        deceleration_m_s2=0.40,
        stop_buffer_m=0.15,
    )
    assert not assessment.hazard
    assert assessment.clearance_m is None
