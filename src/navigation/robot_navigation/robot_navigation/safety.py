"""Fail-safe runtime obstacle checks independent of SLAM and global planning."""

from dataclasses import dataclass
from typing import Iterable, Optional

from robot_navigation.geometry import (
    FootprintBounds,
    Point2D,
    directional_obstacle_clearance,
    stopping_lookahead_distance,
)

_VALID_DIRECTIONS = ('+X', '-X', '+Y', '-Y')


@dataclass(frozen=True)
class SafetyAssessment:
    """One immediate stop decision in the robot base frame."""

    hazard: bool
    direction: Optional[str]
    clearance_m: Optional[float]
    lookahead_m: float


def select_motion_direction(
    velocity_x_m_s: float,
    velocity_y_m_s: float,
    velocity_tolerance_m_s: float,
    commanded_direction: Optional[str] = None,
    segment_direction: Optional[str] = None,
) -> Optional[str]:
    """Choose the safest representation of the chassis's current axis motion.

    Measured odometry velocity has highest priority because it represents what
    the chassis is actually doing.  The last actuator-level chassis command is used
    while stopped/pausing so a persistent obstacle remains associated with the
    motion that was interrupted.  The published path segment is only a final
    fallback and therefore cannot silently override real motion.
    """
    tolerance = abs(float(velocity_tolerance_m_s))
    vx = float(velocity_x_m_s)
    vy = float(velocity_y_m_s)
    x_active = abs(vx) > tolerance
    y_active = abs(vy) > tolerance

    # This chassis is forbidden to move on both axes.  Returning None makes the
    # caller fail safe rather than guessing a direction.
    if x_active and y_active:
        return None
    if x_active:
        return '+X' if vx > 0.0 else '-X'
    if y_active:
        return '+Y' if vy > 0.0 else '-Y'

    if commanded_direction in _VALID_DIRECTIONS:
        return commanded_direction
    if segment_direction in _VALID_DIRECTIONS:
        return segment_direction
    return None


def assess_directional_hazard(
    obstacles_base: Iterable[Point2D],
    direction: Optional[str],
    footprint: FootprintBounds,
    speed_m_s: float,
    minimum_lookahead_m: float,
    reaction_time_s: float,
    deceleration_m_s2: float,
    stop_buffer_m: float,
) -> SafetyAssessment:
    """Assess red LaserScan hit points directly in ``base_footprint``.

    The emergency stop decision intentionally does not depend on ``map``,
    ``odom`` obstacle coordinates, SLAM, A*, or the active path publication.
    Those components remain useful for detour planning after the chassis has
    already stopped.
    """
    if direction not in _VALID_DIRECTIONS:
        return SafetyAssessment(
            hazard=False,
            direction=None,
            clearance_m=None,
            lookahead_m=0.0,
        )

    lookahead = stopping_lookahead_distance(
        speed_m_s=speed_m_s,
        minimum_lookahead_m=minimum_lookahead_m,
        reaction_time_s=reaction_time_s,
        deceleration_m_s2=deceleration_m_s2,
        stop_buffer_m=stop_buffer_m,
    )
    clearance = directional_obstacle_clearance(
        obstacles=obstacles_base,
        base_x=0.0,
        base_y=0.0,
        direction=direction,
        footprint=footprint,
    )
    return SafetyAssessment(
        hazard=clearance is not None and clearance <= lookahead,
        direction=direction,
        clearance_m=clearance,
        lookahead_m=lookahead,
    )
