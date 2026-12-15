import pytest

from rebar_navigation.astar import astar_path
from rebar_navigation.grid import LocalGrid


def test_astar_honors_expired_deadline():
    grid = LocalGrid(
        center_x=0.0,
        center_y=0.0,
        size_m=4.0,
        resolution_m=1.0,
    )

    for x in range(grid.width_cells):
        for y in range(grid.height_cells):
            grid.mark_free((x, y))

    with pytest.raises(TimeoutError):
        astar_path(
            grid=grid,
            start=(0, 0),
            goal=(3, 3),
            blocked_cells=set(),
            deadline_monotonic_s=0.0,
        )
