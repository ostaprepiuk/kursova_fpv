import pytest

from uav_mission.core.costmap import Costmap, inflate, disk_offsets
from uav_mission.core.grid import OCCUPIED


def test_disk_offsets_radius():
    offsets = disk_offsets(2)
    assert (0, 2) in offsets and (2, 0) in offsets
    assert (2, 2) not in offsets
    assert len(disk_offsets(0)) == 1


def test_inflation_blocks_cells_within_margin(open_grid):
    open_grid.data[15, 20] = OCCUPIED
    blocked = inflate(open_grid, 0.3)
    assert blocked[15, 23]
    assert blocked[18, 20]
    assert not blocked[15, 24]
    assert not blocked[17, 23]


def test_zero_margin_keeps_only_obstacles(open_grid):
    open_grid.data[1, 1] = OCCUPIED
    blocked = inflate(open_grid, 0.0)
    assert blocked.sum() == 1


@pytest.mark.parametrize("margin,expected", [(0.4, 9), (0.5, 11), (0.6, 13)])
def test_corridor_width_shrinks_with_margin(open_grid, margin, expected):
    open_grid.data[:, 10] = OCCUPIED
    blocked = inflate(open_grid, margin)
    assert blocked[0].sum() == expected


def test_unknown_cells_cost_more(unknown_grid):
    cm = Costmap(unknown_grid, 0.3, unknown_cost=4.0)
    assert cm.step_cost(1, 1) == 4.0
    assert cm.passable(1, 1)


def test_nearest_free_finds_closest_cell(open_grid):
    open_grid.data[10, 10] = OCCUPIED
    cm = Costmap(open_grid, 0.2)
    free = cm.nearest_free(10, 10, 5)
    assert free is not None and cm.passable(*free)
    assert (free[0] - 10) ** 2 + (free[1] - 10) ** 2 > 4
    assert max(abs(free[0] - 10), abs(free[1] - 10)) <= 3


def test_nearest_free_returns_none_when_everything_blocked(open_grid):
    open_grid.data[:, :] = OCCUPIED
    assert Costmap(open_grid, 0.1).nearest_free(5, 5, 3) is None


def test_to_occupancy_marks_inflated_cells(open_grid):
    open_grid.data[5, 5] = OCCUPIED
    occ = Costmap(open_grid, 0.1).to_occupancy()
    assert occ[5, 5] == OCCUPIED
    assert occ[5, 6] == 99
