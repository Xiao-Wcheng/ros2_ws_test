"""Observed rolling grid utilities used by local detour planning."""

from math import ceil, floor, hypot
from typing import Iterable, Iterator, Set, Tuple

from robot_navigation.geometry import FootprintBounds

GridCell = Tuple[int, int]
WorldPoint = Tuple[float, float]


def bresenham_cells(start: GridCell, end: GridCell) -> Iterator[GridCell]:
    """Yield inclusive integer cells on a discrete line."""
    x0, y0 = start
    x1, y1 = end
    dx = abs(x1 - x0)
    sx = 1 if x0 < x1 else -1
    dy = -abs(y1 - y0)
    sy = 1 if y0 < y1 else -1
    error = dx + dy

    while True:
        yield (x0, y0)
        if x0 == x1 and y0 == y1:
            return
        twice_error = 2 * error
        if twice_error >= dy:
            error += dy
            x0 += sx
        if twice_error <= dx:
            error += dx
            y0 += sy


class LocalGrid:
    """Square rolling grid with explicit observed-free and occupied sets."""

    def __init__(
        self,
        center_x: float,
        center_y: float,
        size_m: float,
        resolution_m: float,
    ) -> None:
        if size_m <= 0.0:
            raise ValueError("size_m must be greater than zero")
        if resolution_m <= 0.0:
            raise ValueError("resolution_m must be greater than zero")

        self.resolution_m = float(resolution_m)
        self.width_cells = max(1, int(ceil(size_m / resolution_m)))
        self.height_cells = self.width_cells
        actual_size = self.width_cells * self.resolution_m
        self.origin_x = float(center_x) - actual_size / 2.0
        self.origin_y = float(center_y) - actual_size / 2.0
        self.free_cells: Set[GridCell] = set()
        self.occupied_cells: Set[GridCell] = set()

    def in_bounds(self, cell: GridCell) -> bool:
        x, y = cell
        return 0 <= x < self.width_cells and 0 <= y < self.height_cells

    def world_to_cell(self, x: float, y: float) -> GridCell:
        return (
            int(floor((x - self.origin_x) / self.resolution_m)),
            int(floor((y - self.origin_y) / self.resolution_m)),
        )

    def cell_to_world(self, cell: GridCell) -> WorldPoint:
        x, y = cell
        return (
            self.origin_x + (x + 0.5) * self.resolution_m,
            self.origin_y + (y + 0.5) * self.resolution_m,
        )

    def mark_free(self, cell: GridCell) -> None:
        if self.in_bounds(cell) and cell not in self.occupied_cells:
            self.free_cells.add(cell)

    def mark_occupied(self, cell: GridCell) -> None:
        if self.in_bounds(cell):
            self.occupied_cells.add(cell)
            self.free_cells.discard(cell)

    def mark_unknown(self, cell: GridCell) -> None:
        """Invalidate stale free space while preserving known occupancy."""
        if self.in_bounds(cell) and cell not in self.occupied_cells:
            self.free_cells.discard(cell)

    def mark_ray(
        self,
        start: WorldPoint,
        end: WorldPoint,
        hit: bool,
    ) -> None:
        cells = [
            cell
            for cell in bresenham_cells(
                self.world_to_cell(*start),
                self.world_to_cell(*end),
            )
            if self.in_bounds(cell)
        ]
        if not cells:
            return
        free_cells = cells[:-1] if hit else cells
        for cell in free_cells:
            self.mark_free(cell)
        if hit:
            self.mark_occupied(cells[-1])

    def mark_free_disc(self, center: WorldPoint, radius_m: float) -> None:
        """Mark a small observed area around the robot base as free."""
        radius_cells = int(ceil(radius_m / self.resolution_m))
        center_cell = self.world_to_cell(*center)
        for dx in range(-radius_cells, radius_cells + 1):
            for dy in range(-radius_cells, radius_cells + 1):
                if dx * dx + dy * dy <= radius_cells * radius_cells:
                    self.mark_free((center_cell[0] + dx, center_cell[1] + dy))

    def is_traversable(
        self,
        cell: GridCell,
        blocked_cells: Set[GridCell],
        require_observed: bool = True,
    ) -> bool:
        if not self.in_bounds(cell):
            return False
        if cell in self.occupied_cells or cell in blocked_cells:
            return False
        if require_observed and cell not in self.free_cells:
            return False
        return True


def _cell_range_for_world_interval(
    grid: LocalGrid,
    minimum: float,
    maximum: float,
    axis: int,
) -> range:
    if axis == 0:
        low = grid.world_to_cell(minimum, grid.origin_y)[0]
        high = grid.world_to_cell(maximum, grid.origin_y)[0]
        limit = grid.width_cells
    else:
        low = grid.world_to_cell(grid.origin_x, minimum)[1]
        high = grid.world_to_cell(grid.origin_x, maximum)[1]
        limit = grid.height_cells
    return range(max(0, low), min(limit - 1, high) + 1)




def mark_occlusion_shadow(
    grid: LocalGrid,
    origin: WorldPoint,
    endpoint: WorldPoint,
    shadow_length_m: float,
) -> None:
    """Invalidate stale free cells directly behind a current laser hit.

    A current hit proves free space only up to the visible surface.  When a
    dynamic object was not present in an older map, retaining old free cells
    immediately behind that surface can let a planner cut through the unseen
    body of the object.  A short configurable shadow keeps that occluded space
    unavailable until a later scan observes it from another viewpoint.
    """
    if shadow_length_m < 0.0:
        raise ValueError('shadow_length_m must be non-negative')
    if shadow_length_m == 0.0:
        return

    dx = endpoint[0] - origin[0]
    dy = endpoint[1] - origin[1]
    distance = hypot(dx, dy)
    if distance <= 1e-9:
        return
    scale = shadow_length_m / distance
    shadow_end = (
        endpoint[0] + dx * scale,
        endpoint[1] + dy * scale,
    )
    cells = list(
        bresenham_cells(
            grid.world_to_cell(*endpoint),
            grid.world_to_cell(*shadow_end),
        )
    )
    for cell in cells[1:]:
        grid.mark_unknown(cell)

def footprint_is_safe(
    grid: LocalGrid,
    base_cell: GridCell,
    footprint: FootprintBounds,
    unknown_is_blocked: bool = True,
) -> bool:
    """Validate the whole footprint against occupancy and optional unknown."""
    if not grid.in_bounds(base_cell):
        return False

    base_x, base_y = grid.cell_to_world(base_cell)
    x_min_world = base_x + footprint.x_min
    x_max_world = base_x + footprint.x_max
    y_min_world = base_y + footprint.y_min
    y_max_world = base_y + footprint.y_max

    x_min = grid.world_to_cell(x_min_world, base_y)[0]
    x_max = grid.world_to_cell(x_max_world, base_y)[0]
    y_min = grid.world_to_cell(base_x, y_min_world)[1]
    y_max = grid.world_to_cell(base_x, y_max_world)[1]

    if (
        x_min < 0
        or y_min < 0
        or x_max >= grid.width_cells
        or y_max >= grid.height_cells
    ):
        return False

    for x_cell in range(x_min, x_max + 1):
        for y_cell in range(y_min, y_max + 1):
            cell = (x_cell, y_cell)
            if cell in grid.occupied_cells:
                return False
            if unknown_is_blocked and cell not in grid.free_cells:
                return False
    return True


def footprint_is_observed_free(
    grid: LocalGrid,
    base_cell: GridCell,
    footprint: FootprintBounds,
) -> bool:
    """Backward-compatible strict known-free footprint validation."""
    return footprint_is_safe(
        grid, base_cell, footprint, unknown_is_blocked=True
    )

def inflate_obstacles(
    grid: LocalGrid,
    footprint: FootprintBounds,
    occupied_cells: Iterable[GridCell] | None = None,
) -> Set[GridCell]:
    """Return forbidden base cells for an asymmetric robot footprint."""
    blocked: Set[GridCell] = set()
    obstacles = (
        grid.occupied_cells
        if occupied_cells is None
        else occupied_cells
    )

    for obstacle_cell in obstacles:
        obstacle_x, obstacle_y = grid.cell_to_world(obstacle_cell)
        base_x_min = obstacle_x - footprint.x_max
        base_x_max = obstacle_x - footprint.x_min
        base_y_min = obstacle_y - footprint.y_max
        base_y_max = obstacle_y - footprint.y_min

        x_cells = _cell_range_for_world_interval(
            grid, base_x_min, base_x_max, axis=0
        )
        y_cells = _cell_range_for_world_interval(
            grid, base_y_min, base_y_max, axis=1
        )
        for x in x_cells:
            for y in y_cells:
                blocked.add((x, y))

    return blocked


def mark_footprint_free(
    grid: LocalGrid,
    base_point: WorldPoint,
    footprint: FootprintBounds,
) -> None:
    """Clear the robot's current footprint from the local obstacle grid."""
    base_x, base_y = base_point
    x_min = grid.world_to_cell(base_x + footprint.x_min, base_y)[0]
    x_max = grid.world_to_cell(base_x + footprint.x_max, base_y)[0]
    y_min = grid.world_to_cell(base_x, base_y + footprint.y_min)[1]
    y_max = grid.world_to_cell(base_x, base_y + footprint.y_max)[1]
    for x_cell in range(max(0, x_min), min(grid.width_cells - 1, x_max) + 1):
        for y_cell in range(max(0, y_min), min(grid.height_cells - 1, y_max) + 1):
            cell = (x_cell, y_cell)
            grid.occupied_cells.discard(cell)
            grid.free_cells.add(cell)
