"""Axis-aligned geometry helpers for the non-rotating rebar cart."""

from dataclasses import dataclass
from typing import Iterable, Optional, Tuple

Point2D = Tuple[float, float]
_VALID_DIRECTIONS = ("+X", "-X", "+Y", "-Y")


@dataclass(frozen=True)
class FootprintBounds:
    """Asymmetric axis-aligned robot bounds relative to ``base``."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float

    def __post_init__(self) -> None:
        if self.x_min >= self.x_max:
            raise ValueError("x_min must be smaller than x_max")
        if self.y_min >= self.y_max:
            raise ValueError("y_min must be smaller than y_max")

    def expanded(self, margin_m: float) -> "FootprintBounds":
        """Return bounds expanded equally on every side."""
        if margin_m < 0.0:
            raise ValueError("margin_m must not be negative")
        return FootprintBounds(
            self.x_min - margin_m,
            self.x_max + margin_m,
            self.y_min - margin_m,
            self.y_max + margin_m,
        )


def directional_obstacle_clearance(
    obstacles: Iterable[Point2D],
    base_x: float,
    base_y: float,
    direction: str,
    footprint: FootprintBounds,
) -> Optional[float]:
    """Return nearest clearance from the moving footprint face to a hit.

    Only points inside the footprint's lateral corridor and not completely
    behind the footprint are considered. Negative values mean an obstacle is
    already inside the protected footprint.
    """
    if direction not in _VALID_DIRECTIONS:
        raise ValueError(
            "direction must be '+X', '-X', '+Y', or '-Y'"
        )

    x_min = base_x + footprint.x_min
    x_max = base_x + footprint.x_max
    y_min = base_y + footprint.y_min
    y_max = base_y + footprint.y_max
    clearances = []

    for x, y in obstacles:
        if direction == "+Y":
            if not (x_min <= x <= x_max) or y < y_min:
                continue
            clearances.append(y - y_max)
        elif direction == "-Y":
            if not (x_min <= x <= x_max) or y > y_max:
                continue
            clearances.append(y_min - y)
        elif direction == "+X":
            if not (y_min <= y <= y_max) or x < x_min:
                continue
            clearances.append(x - x_max)
        else:
            if not (y_min <= y <= y_max) or x > x_max:
                continue
            clearances.append(x_min - x)

    return min(clearances) if clearances else None


def stopping_lookahead_distance(
    speed_m_s: float,
    minimum_lookahead_m: float,
    reaction_time_s: float,
    deceleration_m_s2: float,
    stop_buffer_m: float,
) -> float:
    """Return a conservative forward safety distance for current speed."""
    if minimum_lookahead_m < 0.0:
        raise ValueError("minimum_lookahead_m must be non-negative")
    if reaction_time_s < 0.0:
        raise ValueError("reaction_time_s must be non-negative")
    if deceleration_m_s2 <= 0.0:
        raise ValueError("deceleration_m_s2 must be greater than zero")
    if stop_buffer_m < 0.0:
        raise ValueError("stop_buffer_m must be non-negative")

    speed = abs(float(speed_m_s))
    dynamic_distance = (
        speed * reaction_time_s
        + speed * speed / (2.0 * deceleration_m_s2)
        + stop_buffer_m
    )
    return max(float(minimum_lookahead_m), dynamic_distance)


def swept_bounds(
    base_x: float,
    base_y: float,
    direction: str,
    travel_distance_m: float,
    footprint: FootprintBounds,
) -> FootprintBounds:
    """Return the footprint union while moving on one cart axis."""
    if direction not in _VALID_DIRECTIONS:
        raise ValueError(
            "direction must be '+X', '-X', '+Y', or '-Y'"
        )
    if travel_distance_m < 0.0:
        raise ValueError("travel_distance_m must not be negative")

    x_min = base_x + footprint.x_min
    x_max = base_x + footprint.x_max
    y_min = base_y + footprint.y_min
    y_max = base_y + footprint.y_max

    if direction == "+X":
        x_max += travel_distance_m
    elif direction == "-X":
        x_min -= travel_distance_m
    elif direction == "+Y":
        y_max += travel_distance_m
    else:
        y_min -= travel_distance_m

    return FootprintBounds(x_min, x_max, y_min, y_max)


def obstacle_in_swept_corridor(
    obstacles: Iterable[Point2D],
    base_x: float,
    base_y: float,
    direction: str,
    travel_distance_m: float,
    footprint: FootprintBounds,
) -> bool:
    """Return whether any obstacle lies in the swept footprint."""
    bounds = swept_bounds(
        base_x=base_x,
        base_y=base_y,
        direction=direction,
        travel_distance_m=travel_distance_m,
        footprint=footprint,
    )
    return any(
        bounds.x_min <= x <= bounds.x_max
        and bounds.y_min <= y <= bounds.y_max
        for x, y in obstacles
    )
