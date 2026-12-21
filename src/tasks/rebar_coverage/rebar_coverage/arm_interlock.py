"""Pure joint-state checks for the chassis/arm movement interlock."""

from math import isfinite
from typing import Sequence


def joints_within_home_tolerance(
    joint_names: Sequence[str],
    joint_positions: Sequence[float],
    home_joint_names: Sequence[str],
    home_positions: Sequence[float],
    tolerance_rad: float,
) -> bool:
    """Return whether every configured arm joint is present and at HOME."""
    if len(joint_names) != len(joint_positions):
        return False
    if len(home_joint_names) != len(home_positions):
        raise ValueError(
            "home joint names and positions must have the same length"
        )
    if not isfinite(tolerance_rad) or tolerance_rad < 0.0:
        raise ValueError("tolerance_rad must be finite and non-negative")

    positions_by_name = {
        str(name): float(position)
        for name, position in zip(joint_names, joint_positions)
    }
    if len(positions_by_name) != len(joint_names):
        return False
    for name, target in zip(home_joint_names, home_positions):
        if name not in positions_by_name:
            return False
        error = positions_by_name[name] - float(target)
        if not isfinite(error) or abs(error) > tolerance_rad:
            return False
    return True
