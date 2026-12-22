#!/usr/bin/env python3
"""Pure filtering logic for masking robot-arm returns in a LaserScan."""

import math
from typing import Iterable, List, Optional, Sequence


def mask_self_returns(
    ranges: Iterable[float],
    angle_min: float,
    angle_increment: float,
    blocked_angle_min: float,
    blocked_angle_max: float,
    self_range_max: float,
    body_bounds: Optional[Sequence[float]] = None,
    laser_x_m: float = 0.0,
    laser_y_m: float = 0.0,
    laser_yaw_rad: float = 0.0,
) -> List[float]:
    """Return a copy with near robot-arm returns replaced by NaN.

    Only finite measurements that are both inside the configured HOME-pose
    arm sector and no farther than ``self_range_max`` are masked. Farther
    measurements are preserved, preventing the filter from deleting valid
    obstacles merely because they share the same bearing.
    With ``body_bounds`` supplied, the physical HOME envelope replaces
    the sector test: near interior hits are masked at every bearing, while
    exterior hits remain visible. Zero/NaN/Inf samples stay unknown.
    """
    filtered = list(ranges)
    if body_bounds is not None:
        if (len(body_bounds) != 4 or not all(math.isfinite(v) for v in body_bounds)
                or body_bounds[0] >= body_bounds[1] or body_bounds[2] >= body_bounds[3]):
            raise ValueError('body_bounds must be finite xmin,xmax,ymin,ymax')
        if not all(math.isfinite(v) for v in (laser_x_m, laser_y_m, laser_yaw_rad)):
            raise ValueError('laser mount must be finite')

    span = blocked_angle_max - blocked_angle_min
    for index, distance in enumerate(filtered):
        if not (math.isfinite(distance) and 0.0 < distance <= self_range_max):
            continue
        angle = angle_min + index * angle_increment
        if body_bounds is None:
            # Permit sectors that cross the -pi/+pi boundary.
            is_self = span >= math.tau or (angle - blocked_angle_min) % math.tau <= span
        else:
            # Apply the physical HOME envelope without navigation clearance.
            bearing = angle + laser_yaw_rad
            x = laser_x_m + distance * math.cos(bearing)
            y = laser_y_m + distance * math.sin(bearing)
            is_self = (body_bounds[0] <= x <= body_bounds[1]
                       and body_bounds[2] <= y <= body_bounds[3])
        if is_self:
            filtered[index] = math.nan

    return filtered
