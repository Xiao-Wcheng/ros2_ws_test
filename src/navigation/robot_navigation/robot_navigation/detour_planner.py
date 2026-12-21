"""Plan a return to the route for a chassis that moves one axis at a time."""

from dataclasses import dataclass
from math import ceil, hypot
from time import monotonic
from typing import Callable, Iterable, Optional, Sequence, Set, Tuple

from robot_navigation.astar import astar_path, compress_cell_path
from robot_navigation.geometry import FootprintBounds, Point2D
from robot_navigation.grid import (
    GridCell,
    LocalGrid,
    bresenham_cells,
    footprint_is_observed_free,
    footprint_is_safe,
    inflate_obstacles,
)

_EPSILON = 1e-6


@dataclass(frozen=True)
class AxisSegment:
    """One original coverage segment aligned to X or Y."""

    start: Point2D
    end: Point2D

    @property
    def direction(self) -> str:
        dx = self.end[0] - self.start[0]
        dy = self.end[1] - self.start[1]
        if abs(dx) <= _EPSILON and dy > _EPSILON:
            return "+Y"
        if abs(dx) <= _EPSILON and dy < -_EPSILON:
            return "-Y"
        if abs(dy) <= _EPSILON and dx > _EPSILON:
            return "+X"
        if abs(dy) <= _EPSILON and dx < -_EPSILON:
            return "-X"
        raise ValueError("original segment must be axis-aligned and non-zero")

    @property
    def length_m(self) -> float:
        return hypot(
            self.end[0] - self.start[0],
            self.end[1] - self.start[1],
        )

    def point_at(self, progress_m: float) -> Point2D:
        progress = max(0.0, min(self.length_m, progress_m))
        if self.direction == "+X":
            return (self.start[0] + progress, self.start[1])
        if self.direction == "-X":
            return (self.start[0] - progress, self.start[1])
        if self.direction == "+Y":
            return (self.start[0], self.start[1] + progress)
        return (self.start[0], self.start[1] - progress)

    def progress_of(self, point: Point2D) -> float:
        if self.direction == "+X":
            return point[0] - self.start[0]
        if self.direction == "-X":
            return self.start[0] - point[0]
        if self.direction == "+Y":
            return point[1] - self.start[1]
        return self.start[1] - point[1]



def make_axis_segment(
    start: Point2D,
    end: Point2D,
) -> Optional[AxisSegment]:
    """Return a validated cardinal, non-zero segment or ``None``."""
    segment = AxisSegment(start, end)
    try:
        segment.direction
    except ValueError:
        return None
    return segment


@dataclass(frozen=True)
class DetourPlan:
    """Result of a local return-to-route planning request."""

    success: bool
    waypoints: Tuple[Point2D, ...]
    return_point: Optional[Point2D]
    window_size_m: Optional[float]
    reason: str


def _lateral_overlap(
    segment: AxisSegment,
    obstacle: Point2D,
    footprint: FootprintBounds,
) -> bool:
    if segment.direction in ("+Y", "-Y"):
        relative = obstacle[0] - segment.start[0]
        return footprint.x_min <= relative <= footprint.x_max
    relative = obstacle[1] - segment.start[1]
    return footprint.y_min <= relative <= footprint.y_max


def _forward_projection(segment: AxisSegment, obstacle: Point2D) -> float:
    return segment.progress_of(obstacle)


def required_return_progress(
    segment: AxisSegment,
    obstacles: Iterable[Point2D],
    footprint: FootprintBounds,
    clearance_m: float = 0.1,
) -> float:
    """Return minimum progress that places the full chassis beyond obstacles."""
    if clearance_m < 0.0:
        raise ValueError("clearance_m must not be negative")

    required = 0.0
    direction = segment.direction
    for obstacle in obstacles:
        projection = _forward_projection(segment, obstacle)
        if projection < 0.0 or projection > segment.length_m:
            continue
        if not _lateral_overlap(segment, obstacle, footprint):
            continue

        if direction == "+Y":
            candidate = projection - footprint.y_min
        elif direction == "-Y":
            candidate = projection + footprint.y_max
        elif direction == "+X":
            candidate = projection - footprint.x_min
        else:
            candidate = projection + footprint.x_max
        required = max(required, candidate + clearance_m)

    return min(segment.length_m, required)


def _reverse_delta(direction: str) -> Tuple[int, int]:
    if direction == "+X":
        return (-1, 0)
    if direction == "-X":
        return (1, 0)
    if direction == "+Y":
        return (0, -1)
    return (0, 1)


def _candidate_progresses(
    segment: AxisSegment,
    minimum_progress: float,
    step_m: float,
    preferred_return_point: Optional[Point2D],
) -> Sequence[float]:
    if step_m <= 0.0:
        raise ValueError("return_search_step_m must be greater than zero")

    progresses = []
    if preferred_return_point is not None:
        preferred = segment.progress_of(preferred_return_point)
        if (
            minimum_progress - _EPSILON
            <= preferred
            <= segment.length_m + _EPSILON
        ):
            progresses.append(max(0.0, min(segment.length_m, preferred)))

    start_index = int(ceil(max(0.0, minimum_progress) / step_m))
    end_index = int(ceil(segment.length_m / step_m))
    for index in range(start_index, end_index + 1):
        progress = min(segment.length_m, index * step_m)
        if not any(
            abs(progress - existing) <= _EPSILON
            for existing in progresses
        ):
            progresses.append(progress)
    if not progresses or abs(progresses[-1] - segment.length_m) > _EPSILON:
        progresses.append(segment.length_m)
    return progresses



def _orthogonal_world_waypoints(
    grid: LocalGrid,
    cell_path,
    exact_start: Point2D,
    exact_goal: Point2D,
) -> Tuple[Point2D, ...]:
    """Convert grid turns to exact, axis-aligned metric waypoints."""
    compressed = compress_cell_path(cell_path)
    points = [exact_start]

    for previous_cell, cell in zip(compressed, compressed[1:]):
        cell_x, cell_y = grid.cell_to_world(cell)
        previous = points[-1]
        dx = cell[0] - previous_cell[0]
        dy = cell[1] - previous_cell[1]
        if dx != 0 and dy == 0:
            candidate = (cell_x, previous[1])
        elif dy != 0 and dx == 0:
            candidate = (previous[0], cell_y)
        else:
            raise ValueError("compressed grid path contains a diagonal move")
        if (
            hypot(
                candidate[0] - previous[0],
                candidate[1] - previous[1],
            )
            > _EPSILON
        ):
            points.append(candidate)

    current = points[-1]
    if abs(current[0] - exact_goal[0]) > _EPSILON:
        points.append((exact_goal[0], current[1]))
        current = points[-1]
    if abs(current[1] - exact_goal[1]) > _EPSILON:
        points.append((current[0], exact_goal[1]))
    if points[-1] != exact_goal:
        points[-1] = exact_goal
    return tuple(points)

def orthogonal_path_is_safe(
    grid: LocalGrid,
    waypoints: Sequence[Point2D],
    blocked_cells: Set[GridCell],
    footprint: Optional[FootprintBounds] = None,
    unknown_is_blocked: bool = True,
) -> bool:
    """Validate every cell traversed by final metric orthogonal waypoints."""
    if len(waypoints) < 2:
        return False

    for start, end in zip(waypoints, waypoints[1:]):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        if abs(dx) > _EPSILON and abs(dy) > _EPSILON:
            return False
        if abs(dx) <= _EPSILON and abs(dy) <= _EPSILON:
            continue

        start_cell = grid.world_to_cell(*start)
        end_cell = grid.world_to_cell(*end)
        for cell in bresenham_cells(start_cell, end_cell):
            if not grid.is_traversable(
                cell, blocked_cells, require_observed=unknown_is_blocked
            ):
                return False
            if (
                footprint is not None
                and not footprint_is_safe(
                    grid, cell, footprint, unknown_is_blocked
                )
            ):
                return False
    return True


def plan_return_detour(
    grid_builder: Callable[[float], LocalGrid],
    original_segment: AxisSegment,
    obstacles: Iterable[Point2D],
    footprint: FootprintBounds,
    start_point: Optional[Point2D] = None,
    window_sizes_m: Sequence[float] = (6.0, 10.0, 14.0),
    return_search_step_m: float = 0.1,
    return_clearance_m: float = 0.1,
    preferred_return_point: Optional[Point2D] = None,
    unknown_is_blocked: bool = True,
    deadline_monotonic_s: Optional[float] = None,
) -> DetourPlan:
    """Plan an orthogonal path to a safe point on the original segment."""

    def check_deadline() -> None:
        if (
            deadline_monotonic_s is not None
            and monotonic() >= deadline_monotonic_s
        ):
            raise TimeoutError("detour planning deadline exceeded")

    check_deadline()
    obstacle_points = tuple(obstacles)
    planning_start = (
        original_segment.start if start_point is None else start_point
    )
    minimum_progress = required_return_progress(
        segment=original_segment,
        obstacles=obstacle_points,
        footprint=footprint,
        clearance_m=return_clearance_m,
    )
    minimum_progress = max(return_search_step_m, minimum_progress)
    if minimum_progress > original_segment.length_m + _EPSILON:
        return DetourPlan(False, (), None, None, "return_point_beyond_segment")

    candidates = _candidate_progresses(
        original_segment,
        minimum_progress,
        return_search_step_m,
        preferred_return_point,
    )

    for window_size in window_sizes_m:
        check_deadline()
        grid = grid_builder(float(window_size))
        check_deadline()
        blocked = inflate_obstacles(grid, footprint)
        start_cell = grid.world_to_cell(*planning_start)
        grid.mark_free(start_cell)
        blocked.discard(start_cell)

        for progress in candidates:
            check_deadline()
            return_point = original_segment.point_at(progress)
            goal_cell = grid.world_to_cell(*return_point)
            if not grid.is_traversable(
                goal_cell, blocked, require_observed=unknown_is_blocked
            ):
                continue

            cell_path = astar_path(
                grid=grid,
                start=start_cell,
                goal=goal_cell,
                blocked_cells=blocked,
                reverse_direction=_reverse_delta(original_segment.direction),
                cell_validator=lambda cell: footprint_is_safe(
                    grid, cell, footprint, unknown_is_blocked
                ),
                require_observed=unknown_is_blocked,
                deadline_monotonic_s=deadline_monotonic_s,
            )
            if not cell_path:
                continue

            world_path = _orthogonal_world_waypoints(
                grid=grid,
                cell_path=cell_path,
                exact_start=planning_start,
                exact_goal=return_point,
            )
            if not orthogonal_path_is_safe(
                grid=grid,
                waypoints=world_path,
                blocked_cells=blocked,
                footprint=footprint,
                unknown_is_blocked=unknown_is_blocked,
            ):
                continue
            return DetourPlan(
                success=True,
                waypoints=world_path,
                return_point=return_point,
                window_size_m=float(window_size),
                reason="ok",
            )

    return DetourPlan(
        success=False,
        waypoints=(),
        return_point=None,
        window_size_m=None,
        reason="no_safe_orthogonal_path",
    )
