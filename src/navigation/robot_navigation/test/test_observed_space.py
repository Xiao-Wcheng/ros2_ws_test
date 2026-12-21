from robot_navigation.grid import LocalGrid
from robot_navigation.observed_space import ObservedSpace


def test_previous_free_space_behind_new_dynamic_obstacle_is_preserved():
    memory = ObservedSpace(resolution_m=0.1)
    memory.mark_ray((0.0, 0.0), (0.0, 2.0), hit=False)
    behind_key = memory.world_to_cell(0.0, 1.8)
    assert behind_key in memory.free_cells

    memory.mark_ray((0.0, 0.0), (0.0, 0.8), hit=True)

    assert memory.world_to_cell(0.0, 0.8) in memory.occupied_cells
    assert behind_key in memory.free_cells


def test_free_ray_clears_a_departed_dynamic_obstacle():
    memory = ObservedSpace(resolution_m=0.1)
    obstacle_key = memory.world_to_cell(1.0, 0.0)
    memory.mark_ray((0.0, 0.0), (1.0, 0.0), hit=True)
    assert obstacle_key in memory.occupied_cells

    memory.mark_ray((0.0, 0.0), (2.0, 0.0), hit=False)

    assert obstacle_key not in memory.occupied_cells
    assert obstacle_key in memory.free_cells


def test_observed_memory_populates_a_rolling_local_grid():
    memory = ObservedSpace(resolution_m=0.1)
    memory.mark_ray((0.0, 0.0), (1.0, 0.0), hit=True)
    grid = LocalGrid(0.0, 0.0, size_m=4.0, resolution_m=0.1)

    memory.populate_grid(grid)

    assert grid.world_to_cell(0.5, 0.0) in grid.free_cells
    assert grid.world_to_cell(1.0, 0.0) in grid.occupied_cells


def test_prune_discards_cells_outside_the_retained_square():
    memory = ObservedSpace(resolution_m=0.1)
    memory.mark_ray((0.0, 0.0), (5.0, 0.0), hit=True)

    memory.prune(center=(0.0, 0.0), half_size_m=2.0)

    assert memory.world_to_cell(5.0, 0.0) not in memory.occupied_cells
    assert all(abs(memory.cell_to_world(cell)[0]) <= 2.1 for cell in memory.free_cells)
