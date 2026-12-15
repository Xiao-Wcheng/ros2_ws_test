"""Pure LaserScan sample normalization for safe observed-space updates."""

from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class NormalizedRange:
    """One usable ray distance and whether it ended in an obstacle hit."""

    distance_m: float
    hit: bool


def normalize_laser_range(
    measured_m: float,
    range_min_m: float,
    sensor_range_max_m: float,
    configured_range_max_m: float,
) -> Optional[NormalizedRange]:
    """Classify a scan sample without turning masked NaNs into free space."""
    if range_min_m < 0.0:
        raise ValueError("range_min_m must be non-negative")
    if sensor_range_max_m <= 0.0:
        raise ValueError("sensor_range_max_m must be greater than zero")
    if configured_range_max_m <= 0.0:
        raise ValueError("configured_range_max_m must be greater than zero")

    maximum = min(sensor_range_max_m, configured_range_max_m)
    measured = float(measured_m)
    if math.isnan(measured) or measured == -math.inf:
        return None
    if measured == math.inf:
        return NormalizedRange(maximum, False)
    if measured < range_min_m:
        return None
    if measured > maximum:
        return NormalizedRange(maximum, False)
    return NormalizedRange(measured, True)
