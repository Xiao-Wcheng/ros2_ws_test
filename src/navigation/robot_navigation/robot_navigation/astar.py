"""Four-neighbour A* for a chassis that cannot rotate or move diagonally."""

from heapq import heappop, heappush
from itertools import count
from time import monotonic
from typing import Callable, Dict, Iterable, List, Optional, Set, Tuple

from robot_navigation.grid import GridCell, LocalGrid

Direction = Tuple[int, int]
_NEIGHBOURS: Tuple[Direction, ...] = (
    (1, 0),
    (-1, 0),
    (0, 1),
    (0, -1),
)


def _manhattan(a: GridCell, b: GridCell) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar_path(
    grid: LocalGrid,
    start: GridCell,
    goal: GridCell,
    blocked_cells: Set[GridCell],
    turn_penalty: float = 0.15,
    reverse_direction: Optional[Direction] = None,
    reverse_penalty: float = 0.25,
    cell_validator: Optional[Callable[[GridCell], bool]] = None,
    require_observed: bool = True,
    deadline_monotonic_s: Optional[float] = None,
) -> List[GridCell]:
    """Find an observed-free path with axis-aligned unit moves only."""
    if (
        deadline_monotonic_s is not None
        and monotonic() >= deadline_monotonic_s
    ):
        raise TimeoutError("A* planning deadline exceeded")

    if not grid.in_bounds(start) or not grid.in_bounds(goal):
        return []

    effective_blocked = set(blocked_cells)
    effective_blocked.discard(start)
    if goal in effective_blocked:
        return []
    if goal in grid.occupied_cells:
        return []
    if require_observed and goal not in grid.free_cells:
        return []
    if cell_validator is not None and not cell_validator(goal):
        return []

    start_state = (start, None)
    queue = []
    sequence = count()
    heappush(
        queue,
        (_manhattan(start, goal), 0.0, next(sequence), start_state),
    )
    best_cost: Dict[Tuple[GridCell, Optional[Direction]], float] = {
        start_state: 0.0
    }
    parent: Dict[
        Tuple[GridCell, Optional[Direction]],
        Tuple[GridCell, Optional[Direction]],
    ] = {}
    goal_state = None

    while queue:
        if (
            deadline_monotonic_s is not None
            and monotonic() >= deadline_monotonic_s
        ):
            raise TimeoutError("A* planning deadline exceeded")

        _, cost, _, state = heappop(queue)
        cell, previous_direction = state
        if cost > best_cost.get(state, float("inf")):
            continue
        if cell == goal:
            goal_state = state
            break

        for direction in _NEIGHBOURS:
            next_cell = (cell[0] + direction[0], cell[1] + direction[1])
            if not grid.is_traversable(
                next_cell, effective_blocked, require_observed=require_observed
            ):
                continue
            if cell_validator is not None and not cell_validator(next_cell):
                continue

            step_cost = 1.0
            if (
                previous_direction is not None
                and direction != previous_direction
            ):
                step_cost += turn_penalty
            if (
                reverse_direction is not None
                and direction == reverse_direction
            ):
                step_cost += reverse_penalty

            next_state = (next_cell, direction)
            next_cost = cost + step_cost
            if next_cost >= best_cost.get(next_state, float("inf")):
                continue

            best_cost[next_state] = next_cost
            parent[next_state] = state
            priority = next_cost + _manhattan(next_cell, goal)
            heappush(
                queue,
                (priority, next_cost, next(sequence), next_state),
            )

    if goal_state is None:
        return []

    path = []
    state = goal_state
    while True:
        path.append(state[0])
        if state == start_state:
            break
        state = parent[state]
    path.reverse()
    return path


def compress_cell_path(path: Iterable[GridCell]) -> List[GridCell]:
    """Remove cells that lie between two moves in the same direction."""
    cells = list(path)
    if len(cells) <= 2:
        return cells

    compressed = [cells[0]]
    previous_direction = (
        cells[1][0] - cells[0][0],
        cells[1][1] - cells[0][1],
    )

    for index in range(1, len(cells) - 1):
        direction = (
            cells[index + 1][0] - cells[index][0],
            cells[index + 1][1] - cells[index][1],
        )
        if direction != previous_direction:
            compressed.append(cells[index])
        previous_direction = direction

    compressed.append(cells[-1])
    return compressed
