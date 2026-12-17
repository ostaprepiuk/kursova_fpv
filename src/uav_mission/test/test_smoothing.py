import pytest

from uav_mission.core.costmap import Costmap
from uav_mission.core.grid import OCCUPIED
from uav_mission.core.line_of_sight import supercover, visible
from uav_mission.core.planners import create_planner
from uav_mission.core.smoothing import remove_collinear, smooth, shortcut_pass


def test_remove_collinear_keeps_corners():
    cells = [(0, 0), (0, 1), (0, 2), (1, 2), (2, 2)]
    assert remove_collinear(cells) == [(0, 0), (0, 2), (2, 2)]
    assert remove_collinear([(0, 0), (0, 1)]) == [(0, 0), (0, 1)]


def test_supercover_includes_endpoints_and_is_connected():
    cells = supercover((0, 0), (3, 7))
    assert cells[0] == (0, 0) and cells[-1] == (3, 7)
    for a, b in zip(cells, cells[1:]):
        assert abs(a[0] - b[0]) <= 1 and abs(a[1] - b[1]) <= 1
    assert supercover((2, 2), (2, 2)) == [(2, 2)]


def test_visibility_respects_obstacles(open_grid):
    open_grid.data[5, 5] = OCCUPIED
    cm = Costmap(open_grid, 0.0)
    assert not visible(cm, (5, 0), (5, 10))
    assert visible(cm, (0, 0), (0, 10))


def staircase_path(open_grid):
    cm = Costmap(open_grid, 0.0)
    res = create_planner("A").plan(cm, (0, 0), (20, 30))
    return cm, res.cells


def test_until_stable_reduces_to_straight_line(open_grid):
    cm, cells = staircase_path(open_grid)
    points, iterations = smooth(cm, cells, "until_stable")
    assert points == [(0, 0), (20, 30)]
    assert iterations >= 1


def test_none_mode_only_removes_collinear(open_grid):
    cm, cells = staircase_path(open_grid)
    points, iterations = smooth(cm, cells, "none")
    assert iterations == 0
    assert points == remove_collinear(cells)


def test_single_pass_runs_once(open_grid):
    open_grid.data[0:18, 15] = OCCUPIED
    cm = Costmap(open_grid, 0.0)
    cells = create_planner("A").plan(cm, (0, 0), (0, 30)).cells
    single, it1 = smooth(cm, cells, "single")
    full, it2 = smooth(cm, cells, "until_stable")
    assert it1 == 1
    assert len(full) <= len(single)
    for a, b in zip(full, full[1:]):
        assert visible(cm, a, b)


def test_shortcut_pass_on_short_list():
    assert shortcut_pass(None, [(0, 0), (1, 1)]) == [(0, 0), (1, 1)]


def test_unknown_mode_raises(open_grid):
    cm, cells = staircase_path(open_grid)
    with pytest.raises(ValueError):
        smooth(cm, cells, "magic")
