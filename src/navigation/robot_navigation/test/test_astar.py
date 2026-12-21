from robot_navigation.astar import astar_path, compress_cell_path
from robot_navigation.grid import LocalGrid


def free_grid(size_cells=8):
    grid = LocalGrid(
        center_x=0.0,
        center_y=0.0,
        size_m=float(size_cells),
        resolution_m=1.0,
    )
    for x in range(grid.width_cells):
        for y in range(grid.height_cells):
            grid.mark_free((x, y))
    return grid


def test_astar_uses_only_four_neighbour_steps():
    grid = free_grid()

    path = astar_path(grid, (1, 1), (4, 4), blocked_cells=set())

    assert path[0] == (1, 1)
    assert path[-1] == (4, 4)
    assert len(path) == 7
    assert all(
        abs(x2 - x1) + abs(y2 - y1) == 1
        for (x1, y1), (x2, y2) in zip(path, path[1:])
    )


def test_astar_can_move_backward_when_side_and_forward_cells_are_blocked():
    grid = free_grid()
    start = (3, 3)
    goal = (3, 6)
    blocked = {
        (2, 3), (4, 3), (3, 4),
        (2, 4), (4, 4),
    }

    path = astar_path(grid, start, goal, blocked_cells=blocked)

    assert path[1] == (3, 2)
    assert path[-1] == goal


def test_compress_cell_path_keeps_only_turns_and_endpoints():
    path = [
        (1, 1), (2, 1), (3, 1),
        (3, 2), (3, 3),
        (4, 3),
    ]

    assert compress_cell_path(path) == [
        (1, 1), (3, 1), (3, 3), (4, 3)
    ]


def test_astar_returns_empty_when_goal_is_unreachable():
    grid = free_grid()
    goal = (4, 4)
    blocked = {(3, 4), (5, 4), (4, 3), (4, 5)}

    assert astar_path(grid, (1, 1), goal, blocked_cells=blocked) == []


def test_astar_optional_cell_validator_can_block_unsafe_base_poses():
    grid = free_grid()
    forbidden = {(2, 1), (2, 2), (2, 3)}

    path = astar_path(
        grid,
        (1, 1),
        (4, 1),
        blocked_cells=set(),
        cell_validator=lambda cell: cell not in forbidden,
    )

    assert path
    assert all(cell not in forbidden for cell in path)
