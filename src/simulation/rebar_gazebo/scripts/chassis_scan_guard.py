#!/usr/bin/env python3
"""Pure LaserScan geometry for the simulator's low-level stop interlock."""

import math
from typing import Iterable, Optional

_VALID_DIRECTIONS = ('+X', '-X', '+Y', '-Y')


def scan_is_usable(scan) -> bool:
    """An invalid scan cannot renew the gate. Positive infinity is no return."""
    return (
        all(map(math.isfinite, (scan.angle_min, scan.angle_increment,
                                scan.range_min, scan.range_max)))
        and scan.angle_increment != 0.0
        and 0.0 <= scan.range_min < scan.range_max
        and any(r == math.inf or (r > 0.0 and scan.range_min <= r <= scan.range_max)
                for r in scan.ranges)
    )


def nearest_directional_clearance_from_scan(
    *,
    ranges: Iterable[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    direction: str,
    laser_x_m: float,
    laser_y_m: float,
    laser_yaw_rad: float,
    footprint_x_min_m: float,
    footprint_x_max_m: float,
    footprint_y_min_m: float,
    footprint_y_max_m: float,
    lateral_margin_m: float = 0.0,
) -> Optional[float]:
    """Return nearest obstacle clearance in the current chassis direction.

    The conversion is performed directly from the LaserScan frame using the
    fixed lidar pose.  This deliberately avoids TF, SLAM and map timing so the
    simulator motion bridge can enforce a final independent stop interlock.
    """
    if direction not in _VALID_DIRECTIONS:
        return None
    if angle_increment == 0.0 or range_max <= 0.0:
        return None

    margin = max(0.0, float(lateral_margin_m))
    x_min = float(footprint_x_min_m) - margin
    x_max = float(footprint_x_max_m) + margin
    y_min = float(footprint_y_min_m) - margin
    y_max = float(footprint_y_max_m) + margin

    cosine = math.cos(float(laser_yaw_rad))
    sine = math.sin(float(laser_yaw_rad))
    nearest = None

    for index, measured in enumerate(ranges):
        distance = float(measured)
        if not math.isfinite(distance):
            continue
        if distance < float(range_min) or distance > float(range_max):
            continue

        angle = float(angle_min) + index * float(angle_increment)
        laser_x = distance * math.cos(angle)
        laser_y = distance * math.sin(angle)
        base_x = float(laser_x_m) + cosine * laser_x - sine * laser_y
        base_y = float(laser_y_m) + sine * laser_x + cosine * laser_y

        clearance = None
        if direction == '+Y':
            if (
                x_min <= base_x <= x_max
                and base_y >= float(footprint_y_max_m)
            ):
                clearance = base_y - float(footprint_y_max_m)
        elif direction == '-Y':
            if (
                x_min <= base_x <= x_max
                and base_y <= float(footprint_y_min_m)
            ):
                clearance = float(footprint_y_min_m) - base_y
        elif direction == '+X':
            if (
                y_min <= base_y <= y_max
                and base_x >= float(footprint_x_max_m)
            ):
                clearance = base_x - float(footprint_x_max_m)
        elif direction == '-X':
            if (
                y_min <= base_y <= y_max
                and base_x <= float(footprint_x_min_m)
            ):
                clearance = float(footprint_x_min_m) - base_x

        if clearance is None:
            continue
        if nearest is None or clearance < nearest:
            nearest = clearance

    return nearest


def cardinal_clearances_from_scan(**kwargs):
    """Return nearest clearances for all four legal chassis directions."""
    shared = dict(kwargs)
    shared.pop('direction', None)
    return {
        direction: nearest_directional_clearance_from_scan(
            direction=direction,
            **shared,
        )
        for direction in _VALID_DIRECTIONS
    }


def safety_hazard_with_hysteresis(
    *,
    clearance_m: Optional[float],
    stop_distance_m: float,
    release_distance_m: float,
    latched: bool,
    reason: str,
    scan_fresh: bool,
) -> bool:
    """Return a stable hazard state for stop/wait/detour coordination.

    Before a stop is latched, the normal stop threshold is used.  After an
    obstacle stop is latched, a larger release threshold prevents one noisy
    scan just above the stop distance from looking like a cleared obstacle and
    resetting the 5 s wait timer.  Removing the obstacle produces no finite
    clearance and releases the latch for the high-level clear-confirm flow.
    """
    if not scan_fresh or reason == 'scan_stale':
        return True

    stop_distance = max(0.0, float(stop_distance_m))
    release_distance = max(stop_distance, float(release_distance_m))

    if latched and reason == 'obstacle':
        if clearance_m is None:
            return False
        return float(clearance_m) <= release_distance

    if clearance_m is None:
        return False
    return float(clearance_m) <= stop_distance
