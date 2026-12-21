"""Fixed lidar geometry helpers for the non-rotating orthogonal chassis."""

from dataclasses import dataclass
import math
from typing import Iterable, Optional, Tuple

from robot_navigation.scan_utils import normalize_laser_range

Point2D = Tuple[float, float]


@dataclass(frozen=True)
class FixedScanRay:
    """One laser ray represented directly in odom coordinates."""

    origin: Point2D
    endpoint: Point2D
    hit: bool


def laser_point_to_base(
    *,
    distance_m: float,
    angle_rad: float,
    laser_x_m: float,
    laser_y_m: float,
    laser_yaw_rad: float,
) -> Point2D:
    """Convert a polar laser sample into the fixed base_footprint frame."""
    laser_x = float(distance_m) * math.cos(float(angle_rad))
    laser_y = float(distance_m) * math.sin(float(angle_rad))
    cosine = math.cos(float(laser_yaw_rad))
    sine = math.sin(float(laser_yaw_rad))
    return (
        float(laser_x_m) + cosine * laser_x - sine * laser_y,
        float(laser_y_m) + sine * laser_x + cosine * laser_y,
    )


def scan_to_base_rays(
    *,
    ranges: Iterable[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    sensor_range_max_m: float,
    configured_range_max_m: float,
    laser_x_m: float,
    laser_y_m: float,
    laser_yaw_rad: float,
    odom_x_m: float,
    odom_y_m: float,
) -> Tuple[FixedScanRay, ...]:
    """Build odom rays without TF; the chassis invariant yaw is always zero."""
    odom_origin = (
        float(odom_x_m) + float(laser_x_m),
        float(odom_y_m) + float(laser_y_m),
    )
    rays = []
    for index, measured in enumerate(ranges):
        sample = normalize_laser_range(
            measured_m=float(measured),
            range_min_m=float(range_min),
            sensor_range_max_m=float(sensor_range_max_m),
            configured_range_max_m=float(configured_range_max_m),
        )
        if sample is None:
            continue
        angle = float(angle_min) + index * float(angle_increment)
        base_endpoint = laser_point_to_base(
            distance_m=sample.distance_m,
            angle_rad=angle,
            laser_x_m=laser_x_m,
            laser_y_m=laser_y_m,
            laser_yaw_rad=laser_yaw_rad,
        )
        rays.append(
            FixedScanRay(
                origin=odom_origin,
                endpoint=(
                    float(odom_x_m) + base_endpoint[0],
                    float(odom_y_m) + base_endpoint[1],
                ),
                hit=sample.hit,
            )
        )
    return tuple(rays)



def observed_space_update_due(
    *,
    last_update_wall_s: Optional[float],
    now_wall_s: float,
    update_frequency_hz: float,
) -> bool:
    """Return True when heavy observed-space bookkeeping is due.

    Safety hit extraction still runs for every scan.  Only the expensive
    Bresenham/free-space memory integration is throttled.
    """
    frequency = float(update_frequency_hz)
    if frequency <= 0.0:
        raise ValueError('update_frequency_hz must be greater than zero')
    if last_update_wall_s is None:
        return True
    return float(now_wall_s) - float(last_update_wall_s) >= 1.0 / frequency

def finite_hit_points_base(
    *,
    ranges: Iterable[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    laser_x_m: float,
    laser_y_m: float,
    laser_yaw_rad: float,
) -> Tuple[Point2D, ...]:
    """Return all finite lidar hit endpoints in base_footprint."""
    points = []
    for index, measured in enumerate(ranges):
        distance = float(measured)
        if not math.isfinite(distance):
            continue
        if distance < float(range_min) or distance > float(range_max):
            continue
        points.append(
            laser_point_to_base(
                distance_m=distance,
                angle_rad=float(angle_min) + index * float(angle_increment),
                laser_x_m=laser_x_m,
                laser_y_m=laser_y_m,
                laser_yaw_rad=laser_yaw_rad,
            )
        )
    return tuple(points)


def swept_frontier_observed(**kwargs) -> bool:
    return swept_frontier_block_reason(**kwargs) is None


def swept_frontier_block_reason(
    *, ranges, angle_min, angle_increment, range_min, range_max,
    laser_x_m, laser_y_m, laser_yaw_rad, direction, distance_m, footprint,
) -> Optional[str]:
    """Check scan coverage of the new strip swept by one complete PLC step.

    ``footprint`` includes the chosen clearance. Only the leading strip outside
    the current footprint is checked; the robot's already occupied interior is
    not required to contain lidar returns. Every beam covering that strip must
    have a finite valid return reaching its far edge. Unknown/self-masked rays
    and nearer occluding surfaces cannot authorize a non-interruptible step.
    """
    ranges = tuple(ranges)
    values = (angle_min, angle_increment, range_min, range_max, laser_x_m,
              laser_y_m, laser_yaw_rad, distance_m)
    if (not ranges or not all(math.isfinite(v) for v in values)
            or angle_increment <= 0 or not 0 <= range_min < range_max
            or distance_m <= 0):
        return 'Invalid scan geometry or step distance'
    b = footprint
    if direction == '+Y':
        rect = (b.x_min, b.x_max, b.y_max, b.y_max + distance_m)
    elif direction == '-Y':
        rect = (b.x_min, b.x_max, b.y_min - distance_m, b.y_min)
    elif direction == '+X':
        rect = (b.x_max, b.x_max + distance_m, b.y_min, b.y_max)
    elif direction == '-X':
        rect = (b.x_min - distance_m, b.x_min, b.y_min, b.y_max)
    else:
        raise ValueError('Unknown motion direction')
    xmin, xmax, ymin, ymax = rect
    if xmin <= laser_x_m <= xmax and ymin <= laser_y_m <= ymax:
        return 'Laser origin overlaps the new swept strip; check mounting/footprint'
    center = math.atan2((ymin + ymax)/2 - laser_y_m,
                        (xmin + xmax)/2 - laser_x_m) - laser_yaw_rad
    unwrap = lambda a, ref: ref + math.atan2(math.sin(a-ref), math.cos(a-ref))
    corners = [unwrap(math.atan2(y-laser_y_m, x-laser_x_m)-laser_yaw_rad, center)
               for x in (xmin, xmax) for y in (ymin, ymax)]
    lower, upper = min(corners), max(corners)
    # Include the two silhouette edges as well as all scan bins between them.
    angles = [lower, upper]
    angles.extend(angle_min + i*angle_increment for i in range(
        math.ceil((lower-angle_min)/angle_increment),
        math.floor((upper-angle_min)/angle_increment) + 1))
    scan_center = angle_min + (len(ranges)-1)*angle_increment/2
    for angle in angles:
        nominal = unwrap(angle, scan_center)
        candidates = [round((nominal + turn*2*math.pi-angle_min)/angle_increment)
                      for turn in (-1, 0, 1)]
        candidates = [i for i in candidates if 0 <= i < len(ranges)]
        if not candidates:
            return f'Scan field of view misses laser angle {math.degrees(angle):.1f} deg'
        error = lambda i: abs(unwrap(angle_min+i*angle_increment, angle)-angle)
        index = min(candidates, key=error)
        if error(index) > angle_increment*0.50001:
            return f'Scan field of view misses laser angle {math.degrees(angle):.1f} deg'  # The scanner's field of view does not cover the strip.
        measured = float(ranges[index])
        if not math.isfinite(measured) or not range_min <= measured <= range_max:
            return (f'Unknown/masked ray: index={index}, laser_angle=' f'{math.degrees(angle_min+index*angle_increment):.1f} deg, range={measured}; ' 'the complete swept strip is not observed')
        # Ray/rectangle slab intersection gives the far edge distance.
        near, far = 0.0, math.inf
        dx, dy = math.cos(angle+laser_yaw_rad), math.sin(angle+laser_yaw_rad)
        for origin, delta, lo, hi in ((laser_x_m, dx, xmin, xmax),
                                      (laser_y_m, dy, ymin, ymax)):
            if abs(delta) < 1e-12:
                if not lo-1e-9 <= origin <= hi+1e-9:
                    return 'Ray misses the swept strip; check scan geometry'
                continue
            a, z = sorted(((lo-origin)/delta, (hi-origin)/delta))
            near, far = max(near, a), min(far, z)
        if near > far+1e-8 or far <= 0:
            return 'Ray misses the swept strip; check scan geometry'
        if measured+1e-8 < far:
            return (f'Ray occludes swept strip: index={index}, laser_angle='
                    f'{math.degrees(angle_min+index*angle_increment):.1f} deg, '
                    f'range={measured:.3f} m, required={far:.3f} m')
    return None

# pretrigger_scan_wait_v1


def conservative_single_zero_ranges(ranges, angle_increment, range_min, range_max):
    """Infer only isolated zero bins for static-scene execution checks.

    This is a bounded neighbour estimate, not a measured return or proof
    against an object narrower than the angular sampling gap. Never change
    self-masked NaNs, multiple missing bins, boundary bins or coarse scans.
    """
    original = tuple(float(value) for value in ranges)
    result = list(original)
    if (not math.isfinite(angle_increment)
            or not 0 < angle_increment <= math.radians(1.0) + 1e-9
            or not 0 <= range_min < range_max):
        return result
    for index in range(1, len(original)-1):
        if original[index] != 0.0:
            continue
        neighbours = (original[index-1], original[index+1])
        if not all(math.isfinite(v) and 0 < v and range_min <= v <= range_max
                   for v in neighbours):
            continue
        estimate = min(neighbours) * math.cos(angle_increment) - 0.03
        if range_min < estimate <= range_max:
            result[index] = estimate
    return result

# isolated_zero_guard_v1
