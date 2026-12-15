"""Generate motion steps for rebar coverage paths."""

from dataclasses import dataclass
from typing import List


@dataclass
class MotionStep:
    """Represent one planned robot movement."""

    direction: str
    distance_m: float
    speed_m_s: float
    target_x_m: float
    target_y_m: float
    rebar_count: float = 0.0


def generate_serpentine_path(
    width_m: float,
    length_m: float,
    rebar_pitch_m: float,
    lateral_step_rebars: int,
    longitudinal_speed_m_s: float,
    lateral_speed_m_s: float,
    start_longitudinal_direction: str,
) -> List[MotionStep]:
    """Generate a serpentine path starting from the left boundary."""
    lateral_step_m = rebar_pitch_m * lateral_step_rebars

    current_x_m = 0.0
    if start_longitudinal_direction == "+Y":
        current_y_m = 0.0
    elif start_longitudinal_direction == "-Y":
        current_y_m = length_m
    else:
        raise ValueError(
            "start_longitudinal_direction must be '+Y' or '-Y'"
        )

    direction = start_longitudinal_direction
    steps: List[MotionStep] = []
    tolerance_m = 1e-9

    while True:
        if direction == "+Y":
            target_y_m = length_m
        else:
            target_y_m = 0.0

        steps.append(
            MotionStep(
                direction=direction,
                distance_m=length_m,
                speed_m_s=longitudinal_speed_m_s,
                target_x_m=current_x_m,
                target_y_m=target_y_m,
            )
        )

        current_y_m = target_y_m
        remaining_width_m = width_m - current_x_m

        # Keep every lateral move aligned to a complete integer group of
        # rebars.  The requested width is an upper bound; if less than one
        # full lateral step remains, finish on the current longitudinal line.
        if remaining_width_m + tolerance_m < lateral_step_m:
            break

        lateral_distance_m = lateral_step_m
        lateral_rebar_count = lateral_step_rebars
        current_x_m += lateral_distance_m

        steps.append(
            MotionStep(
                direction="+X",
                distance_m=lateral_distance_m,
                speed_m_s=lateral_speed_m_s,
                target_x_m=current_x_m,
                target_y_m=current_y_m,
                rebar_count=lateral_rebar_count,
            )
        )

        if direction == "+Y":
            direction = "-Y"
        else:
            direction = "+Y"

    return steps
