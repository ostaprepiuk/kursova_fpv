import pytest

from uav_mission.core.grid import GridMap, FREE, OCCUPIED, UNKNOWN


def test_world_to_cell_uses_floor_of_offset(open_grid):
    assert open_grid.world_to_cell(0.0, 0.0) == (0, 0)
    assert open_grid.world_to_cell(0.25, 0.19) == (1, 2)
    assert open_grid.world_to_cell(-0.01, 0.0) == (0, -1)


def test_cell_to_world_returns_cell_center(open_grid):
    x, y = open_grid.cell_to_world(2, 3)
    assert x == pytest.approx(0.35)
    assert y == pytest.approx(0.25)
    assert open_grid.world_to_cell(x, y) == (2, 3)


def test_outside_cells_are_unknown(open_grid):
    assert open_grid.value(-1, 0) == UNKNOWN
    assert open_grid.value(0, 999) == UNKNOWN
    assert open_grid.value(0, 0) == FREE


def test_expanded_to_keeps_existing_data_and_origin_alignment(open_grid):
    open_grid.data[5, 6] = OCCUPIED
    big = open_grid.expanded_to([(-1.0, -0.5), (5.0, 4.0)], 0.2)
    assert big.origin_x <= -1.2 + 1e-9
    assert big.origin_y <= -0.7 + 1e-9
    r, c = big.world_to_cell(*open_grid.cell_to_world(5, 6))
    assert big.value(r, c) == OCCUPIED
    assert big.value(*big.world_to_cell(-1.0, -0.5)) == UNKNOWN
    assert big.width * big.resolution >= 6.0


def test_expanded_to_returns_copy_when_inside(open_grid):
    same = open_grid.expanded_to([(1.0, 1.0)], 0.1)
    assert same.data.shape == open_grid.data.shape
    same.data[0, 0] = OCCUPIED
    assert open_grid.data[0, 0] == FREE


def test_mark_points_ignores_points_outside(open_grid):
    open_grid.mark_points([(0.05, 0.05), (100.0, 100.0)])
    assert open_grid.value(0, 0) == OCCUPIED


def test_from_flat_reshapes_row_major():
    grid = GridMap.from_flat([0, 1, 2, 3, 4, 5], 3, 2, 0.5, 0.0, 0.0)
    assert grid.value(1, 0) == 3
    assert grid.width == 3 and grid.height == 2
