"""Detour geometry derived from the live lidar obstacle boundary.

The robot never rotates.  Therefore an obstacle that blocks the active
coverage segment can be bypassed with three cardinal legs:

1. move sideways until the complete robot body clears the obstacle boundary;
2. move in the original travel direction until the trailing body edge clears
   the obstacle's observed far boundary plus a conservative hidden extent;
3. move sideways back to the original coverage line.

All distances are computed around ``base_footprint``.  Because the lidar hit
points have already been transformed into that frame / odom, the lidar-to-body
offsets are represented exactly by the asymmetric footprint bounds.
"""

from dataclasses import dataclass
from math import hypot
from typing import Iterable, Optional, Sequence, Tuple

from robot_navigation.detour_planner import AxisSegment
from robot_navigation.geometry import FootprintBounds

Point2D = Tuple[float, float]
_EPS = 1e-9


@dataclass(frozen=True)
class ObstacleBounds:
    """Axis-aligned observed obstacle boundary in odom coordinates."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float


@dataclass(frozen=True)
class BoundaryDetourCandidate:
    """One three-leg orthogonal bypass candidate."""

    side: str
    waypoints: Tuple[Point2D, ...]
    lateral_distance_m: float


def _lateral_coordinate(segment: AxisSegment, point: Point2D) -> float:
    if segment.direction in ('+Y', '-Y'):
        return point[0] - segment.start[0]
    return point[1] - segment.start[1]


def _lateral_limits(
    segment: AxisSegment,
    footprint: FootprintBounds,
    margin_m: float,
) -> Tuple[float, float]:
    if segment.direction in ('+Y', '-Y'):
        return footprint.x_min - margin_m, footprint.x_max + margin_m
    return footprint.y_min - margin_m, footprint.y_max + margin_m


def _connected_cluster(
    points: Sequence[Point2D],
    seed_index: int,
    gap_m: float,
) -> Tuple[Point2D, ...]:
    remaining = set(range(len(points)))
    frontier = [seed_index]
    remaining.discard(seed_index)
    cluster = []
    while frontier:
        index = frontier.pop()
        point = points[index]
        cluster.append(point)
        neighbors = [
            other for other in remaining
            if hypot(
                points[other][0] - point[0],
                points[other][1] - point[1],
            ) <= gap_m
        ]
        for other in neighbors:
            remaining.remove(other)
            frontier.append(other)
    return tuple(cluster)


def find_blocking_obstacle_bounds(
    obstacle_points: Iterable[Point2D],
    current_point: Point2D,
    original_segment: AxisSegment,
    footprint: FootprintBounds,
    cluster_gap_m: float = 0.20,
    corridor_margin_m: float = 0.10,
) -> Optional[ObstacleBounds]:
    """Return the nearest lidar cluster blocking the active route.

    Unrelated walls and obstacles outside the swept body corridor are ignored.
    The seed is the nearest point ahead of the stopped robot; connected lidar
    returns around that seed define the observed obstacle maximum boundary.
    """
    if cluster_gap_m <= 0.0:
        raise ValueError('cluster_gap_m must be greater than zero')
    if corridor_margin_m < 0.0:
        raise ValueError('corridor_margin_m must be non-negative')

    points = tuple((float(x), float(y)) for x, y in obstacle_points)
    if not points:
        return None

    current_progress = original_segment.progress_of(current_point)
    lateral_min, lateral_max = _lateral_limits(
        original_segment, footprint, corridor_margin_m
    )

    candidate_indexes = []
    for index, point in enumerate(points):
        progress = original_segment.progress_of(point)
        lateral = _lateral_coordinate(original_segment, point)
        if progress + _EPS < current_progress:
            continue
        if progress > original_segment.length_m + _EPS:
            continue
        if lateral_min <= lateral <= lateral_max:
            candidate_indexes.append(index)
    if not candidate_indexes:
        return None

    seed_index = min(
        candidate_indexes,
        key=lambda index: original_segment.progress_of(points[index]),
    )
    cluster = _connected_cluster(points, seed_index, cluster_gap_m)
    return ObstacleBounds(
        x_min=min(point[0] for point in cluster),
        x_max=max(point[0] for point in cluster),
        y_min=min(point[1] for point in cluster),
        y_max=max(point[1] for point in cluster),
    )


def _append_axis_point(points, point: Point2D) -> None:
    if hypot(points[-1][0] - point[0], points[-1][1] - point[1]) <= _EPS:
        return
    if (
        abs(points[-1][0] - point[0]) > _EPS
        and abs(points[-1][1] - point[1]) > _EPS
    ):
        raise ValueError('boundary detour contains a diagonal segment')
    points.append(point)


def build_boundary_detour_candidates(
    current_point: Point2D,
    original_segment: AxisSegment,
    obstacle: ObstacleBounds,
    footprint: FootprintBounds,
    clearance_m: float = 0.10,
    hidden_extent_m: float = 0.30,
) -> Tuple[BoundaryDetourCandidate, ...]:
    """Build both left/right (or up/down) rectangular bypass candidates.

    ``clearance_m`` is the desired body-to-obstacle gap.  ``hidden_extent_m``
    accounts for the far side that a single lidar viewpoint cannot observe.
    The low-level scan guard remains active during every leg, so if the real
    obstacle is larger the chassis stops and replans from the newly observed
    boundary instead of colliding.
    """
    if clearance_m < 0.0 or hidden_extent_m < 0.0:
        raise ValueError('clearance and hidden extent must be non-negative')

    x, y = current_point
    candidates = []
    direction = original_segment.direction

    if direction in ('+Y', '-Y'):
        # Robot-to-obstacle side clearance.  These equations are equivalent to
        # obstacle max boundary + lidar-to-body offset because footprint is
        # expressed around base_footprint after applying the fixed lidar pose.
        left_x = obstacle.x_min - clearance_m - footprint.x_max
        right_x = obstacle.x_max + clearance_m - footprint.x_min
        if direction == '+Y':
            pass_y = (
                obstacle.y_max + hidden_extent_m + clearance_m
                - footprint.y_min
            )
        else:
            pass_y = (
                obstacle.y_min - hidden_extent_m - clearance_m
                - footprint.y_max
            )
        return_x = original_segment.start[0]
        for side, detour_x in (('-X', left_x), ('+X', right_x)):
            points = [current_point]
            _append_axis_point(points, (detour_x, y))
            _append_axis_point(points, (detour_x, pass_y))
            _append_axis_point(points, (return_x, pass_y))
            candidates.append(BoundaryDetourCandidate(
                side=side,
                waypoints=tuple(points),
                lateral_distance_m=abs(detour_x - x),
            ))
    else:
        down_y = obstacle.y_min - clearance_m - footprint.y_max
        up_y = obstacle.y_max + clearance_m - footprint.y_min
        if direction == '+X':
            pass_x = (
                obstacle.x_max + hidden_extent_m + clearance_m
                - footprint.x_min
            )
        else:
            pass_x = (
                obstacle.x_min - hidden_extent_m - clearance_m
                - footprint.x_max
            )
        return_y = original_segment.start[1]
        for side, detour_y in (('-Y', down_y), ('+Y', up_y)):
            points = [current_point]
            _append_axis_point(points, (x, detour_y))
            _append_axis_point(points, (pass_x, detour_y))
            _append_axis_point(points, (pass_x, return_y))
            candidates.append(BoundaryDetourCandidate(
                side=side,
                waypoints=tuple(points),
                lateral_distance_m=abs(detour_y - y),
            ))

    return tuple(sorted(candidates, key=lambda item: item.lateral_distance_m))



def build_lateral_first_escape_candidates(
    current_point: Point2D,
    original_segment: AxisSegment,
    obstacle: ObstacleBounds,
    footprint: FootprintBounds,
    clearance_m: float = 0.10,
    hidden_extent_m: float = 0.30,
    initial_lateral_distances_m: Sequence[float] = (0.15, 0.30, 0.45),
    retreat_distances_m: Sequence[float] = (0.30, 0.60, 0.90),
    lateral_extra_distances_m: Sequence[float] = (
        0.0, 0.30, 0.60, 0.90, 1.20
    ),
) -> Tuple[BoundaryDetourCandidate, ...]:
    """Generate lateral-first escape paths for tight obstacle layouts."""
    if clearance_m < 0.0 or hidden_extent_m < 0.0:
        raise ValueError(
            'clearance and hidden extent must be non-negative'
        )

    normal = build_boundary_detour_candidates(
        current_point=current_point,
        original_segment=original_segment,
        obstacle=obstacle,
        footprint=footprint,
        clearance_m=clearance_m,
        hidden_extent_m=hidden_extent_m,
    )

    current_progress = original_segment.progress_of(
        current_point
    )

    direction = original_segment.direction
    current_x, current_y = current_point

    candidates = []
    seen = set()

    for base in normal:

        if direction in ('+Y', '-Y'):
            base_lane = base.waypoints[1][0]
            side_sign = (
                1.0 if base_lane > current_x else -1.0
            )
            minimum_lateral = abs(
                base_lane - current_x
            )
            pass_coord = base.waypoints[2][1]

        else:
            base_lane = base.waypoints[1][1]
            side_sign = (
                1.0 if base_lane > current_y else -1.0
            )
            minimum_lateral = abs(
                base_lane - current_y
            )
            pass_coord = base.waypoints[2][0]

        for initial_m in initial_lateral_distances_m:

            if initial_m <= 0.0:
                continue

            # 第一动作只横移一点，不直接冲到最终绕障线
            first_offset = min(
                float(initial_m),
                minimum_lateral,
            )

            if first_offset <= _EPS:
                continue

            for retreat_m in retreat_distances_m:

                if retreat_m <= 0.0:
                    continue

                retreat_progress = max(
                    0.0,
                    current_progress - float(retreat_m),
                )

                if (
                    current_progress - retreat_progress
                    <= _EPS
                ):
                    continue

                route_retreat = (
                    original_segment.point_at(
                        retreat_progress
                    )
                )

                for extra_m in lateral_extra_distances_m:

                    if extra_m < 0.0:
                        continue

                    final_lane = (
                        base_lane
                        + side_sign * float(extra_m)
                    )

                    points = [current_point]

                    if direction in ('+Y', '-Y'):

                        first_lane = (
                            current_x
                            + side_sign * first_offset
                        )

                        # 1. 先横移一点
                        _append_axis_point(
                            points,
                            (first_lane, current_y),
                        )

                        # 2. 再沿原运动方向反向退一点
                        _append_axis_point(
                            points,
                            (
                                first_lane,
                                route_retreat[1],
                            ),
                        )

                        # 3. 有空间的话继续向同侧扩出去
                        _append_axis_point(
                            points,
                            (
                                final_lane,
                                route_retreat[1],
                            ),
                        )

                        # 4. 越过障碍
                        _append_axis_point(
                            points,
                            (
                                final_lane,
                                pass_coord,
                            ),
                        )

                        # 5. 回原 coverage 线
                        _append_axis_point(
                            points,
                            (
                                original_segment.start[0],
                                pass_coord,
                            ),
                        )

                    else:

                        first_lane = (
                            current_y
                            + side_sign * first_offset
                        )

                        _append_axis_point(
                            points,
                            (
                                current_x,
                                first_lane,
                            ),
                        )

                        _append_axis_point(
                            points,
                            (
                                route_retreat[0],
                                first_lane,
                            ),
                        )

                        _append_axis_point(
                            points,
                            (
                                route_retreat[0],
                                final_lane,
                            ),
                        )

                        _append_axis_point(
                            points,
                            (
                                pass_coord,
                                final_lane,
                            ),
                        )

                        _append_axis_point(
                            points,
                            (
                                pass_coord,
                                original_segment.start[1],
                            ),
                        )

                    path = tuple(points)

                    if len(path) < 2:
                        continue

                    if path in seen:
                        continue

                    seen.add(path)

                    path_length = sum(
                        hypot(
                            b[0] - a[0],
                            b[1] - a[1],
                        )
                        for a, b in zip(
                            path,
                            path[1:],
                        )
                    )

                    candidates.append(
                        BoundaryDetourCandidate(
                            side=f'escape_{base.side}',
                            waypoints=path,
                            lateral_distance_m=path_length,
                        )
                    )

    return tuple(
        sorted(
            candidates,
            key=lambda item:
                item.lateral_distance_m,
        )
    )

def boundary_path_is_clear(
    waypoints: Sequence[Point2D],
    obstacle_points: Iterable[Point2D],
    footprint: FootprintBounds,
) -> bool:
    """Return whether every cardinal leg keeps the physical body collision-free."""
    obstacles = tuple(obstacle_points)
    if len(waypoints) < 2:
        return False
    for start, end in zip(waypoints, waypoints[1:]):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        if abs(dx) > _EPS and abs(dy) > _EPS:
            return False
        if abs(dx) <= _EPS and abs(dy) <= _EPS:
            continue
        x_min = start[0] + footprint.x_min
        x_max = start[0] + footprint.x_max
        y_min = start[1] + footprint.y_min
        y_max = start[1] + footprint.y_max
        if dx > _EPS:
            x_max = end[0] + footprint.x_max
        elif dx < -_EPS:
            x_min = end[0] + footprint.x_min
        elif dy > _EPS:
            y_max = end[1] + footprint.y_max
        else:
            y_min = end[1] + footprint.y_min
        if any(
            x_min <= x <= x_max and y_min <= y <= y_max
            for x, y in obstacles
        ):
            return False
    return True
