"""Persistent observed free/occupied cells in the odom coordinate frame."""

from math import floor
from typing import Set, Tuple

from rebar_navigation.grid import LocalGrid, bresenham_cells

WorldCell = Tuple[int, int]
WorldPoint = Tuple[float, float]


class ObservedSpace:
    """Accumulate scan observations while preserving unknown space."""

    def __init__(self, resolution_m: float) -> None:
        if resolution_m <= 0.0:
            raise ValueError("resolution_m must be greater than zero")
        self.resolution_m = float(resolution_m)
        self.free_cells: Set[WorldCell] = set()
        self.occupied_cells: Set[WorldCell] = set()

    def world_to_cell(self, x_m: float, y_m: float) -> WorldCell:
        """Convert an odom point to a stable world-grid cell."""
        return (
            int(floor(float(x_m) / self.resolution_m)),
            int(floor(float(y_m) / self.resolution_m)),
        )

    def cell_to_world(self, cell: WorldCell) -> WorldPoint:
        """Return the centre of a stable world-grid cell."""
        return (
            (cell[0] + 0.5) * self.resolution_m,
            (cell[1] + 0.5) * self.resolution_m,
        )

    def mark_free(self, cell: WorldCell) -> None:
        """Record a current free observation and clear stale occupancy."""
        self.occupied_cells.discard(cell)
        self.free_cells.add(cell)

    def mark_occupied(self, cell: WorldCell) -> None:
        """Record a current obstacle observation."""
        self.free_cells.discard(cell)
        self.occupied_cells.add(cell)

    def mark_ray(
        self,
        start: WorldPoint,
        end: WorldPoint,
        hit: bool,
    ) -> None:
        """Integrate one observed ray into persistent odom-aligned memory."""
        cells = list(
            bresenham_cells(
                self.world_to_cell(*start),
                self.world_to_cell(*end),
            )
        )
        free_cells = cells[:-1] if hit else cells
        for cell in free_cells:
            self.mark_free(cell)
        if hit and cells:
            self.mark_occupied(cells[-1])

    def populate_grid(self, grid: LocalGrid) -> None:
        """Copy a stable snapshot of retained observations into a grid."""
        free_cells = self.free_cells.copy()
        occupied_cells = self.occupied_cells.copy()

        for cell in free_cells:
            grid.mark_free(grid.world_to_cell(*self.cell_to_world(cell)))
        for cell in occupied_cells:
            grid.mark_occupied(grid.world_to_cell(*self.cell_to_world(cell)))

    def prune(self, center: WorldPoint, half_size_m: float) -> None:
        """Discard memory outside a square around the current robot."""
        if half_size_m <= 0.0:
            raise ValueError("half_size_m must be greater than zero")
        center_x, center_y = center

        def retained(cell: WorldCell) -> bool:
            x_m, y_m = self.cell_to_world(cell)
            return (
                abs(x_m - center_x) <= half_size_m
                and abs(y_m - center_y) <= half_size_m
            )

        self.free_cells = {
            cell for cell in self.free_cells if retained(cell)
        }
        self.occupied_cells = {
            cell for cell in self.occupied_cells if retained(cell)
        }
