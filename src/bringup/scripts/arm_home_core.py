#!/usr/bin/env python3
"""Pure validation helpers for the arm HOME publisher."""

from math import isfinite
from typing import Iterable, List, Sequence, Tuple


def validate_home_configuration(
    joint_names: Sequence[str],
    positions: Sequence[float],
    move_duration_sec: float,
    publish_retries: int,
) -> Tuple[List[str], List[float]]:
    """Validate and normalize one arm HOME trajectory configuration."""
    names = [str(name).strip() for name in joint_names]
    values = [float(value) for value in positions]

    if not names:
        raise ValueError("joint_names must not be empty")
    if any(not name for name in names):
        raise ValueError("joint_names must not contain empty names")
    if len(set(names)) != len(names):
        raise ValueError("joint_names must be unique")
    if len(names) != len(values):
        raise ValueError("joint_names and positions must have the same length")
    if any(not isfinite(value) for value in values):
        raise ValueError("positions must contain finite numbers")
    if not isfinite(float(move_duration_sec)) or float(move_duration_sec) <= 0.0:
        raise ValueError("move_duration_sec must be positive")
    if int(publish_retries) < 1:
        raise ValueError("publish_retries must be at least 1")

    return names, values
