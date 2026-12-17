import pytest

from uav_mission.core.costmap import Costmap
from uav_mission.core.grid import OCCUPIED
from uav_mission.core.planners import create_planner, available_planners
from uav_mission.core.planners.heuristics import manhattan, diagonal, euclidean, zero


def test_registry_lists_all_variants():
    assert available_planners() == ["A", "B", "C", "D"]
    assert create_planner("A").name == "astar_manhattan_4"
    assert create_planner("astar_diagonal_8").name == "astar_diagonal_8"


def test_registry_rejects_unknown_code():
    with pytest.raises(ValueError):
        create_planner("Z")


def test_heuristics_values():
    assert manhattan((0, 0), (3, 4)) == 7
    assert diagonal((0, 0), (3, 4)) == pytest.approx(4 + 0.41421356 * 3)
    assert euclidean((0, 0), (3, 4)) == 5
    assert zero((0, 0), (3, 4)) == 0


def test_astar_manhattan_uses_only_straight_moves(open_grid):
    res = create_planner("A").plan(Costmap(open_grid, 0.0), (0, 0), (5, 7))
    assert res.found
    assert res.diagonal_moves == 0
    assert res.straight_moves == 12
    assert res.cost == pytest.approx(12)


def test_eight_connected_uses_diagonals(open_grid):
    res = create_planner("B").plan(Costmap(open_grid, 0.0), (0, 0), (5, 7))
    assert res.diagonal_moves == 5
    assert res.cost == pytest.approx(5 * 2 ** 0.5 + 2)


def test_astar_expands_less_than_dijkstra(open_grid):
    cm = Costmap(open_grid, 0.0)
    a = create_planner("B").plan(cm, (2, 2), (25, 35))
    d = create_planner("D").plan(cm, (2, 2), (25, 35))
    assert a.cost == pytest.approx(d.cost)
    assert a.expanded < d.expanded


def test_weighted_astar_not_worse_in_expansions(open_grid):
    open_grid.data[5:25, 18] = OCCUPIED
    cm = Costmap(open_grid, 0.0)
    w = create_planner("C").plan(cm, (15, 2), (15, 35))
    a = create_planner("B").plan(cm, (15, 2), (15, 35))
    assert w.found and a.found
    assert w.expanded <= a.expanded
    assert w.cost >= a.cost - 1e-9


def test_path_goes_around_wall(open_grid):
    open_grid.data[0:25, 20] = OCCUPIED
    res = create_planner("A").plan(Costmap(open_grid, 0.0), (5, 5), (5, 35))
    assert res.found
    assert max(r for r, _ in res.cells) >= 25
    assert all(open_grid.data[r, c] != OCCUPIED for r, c in res.cells)


def test_no_path_when_goal_enclosed(open_grid):
    open_grid.data[9, 9:14] = OCCUPIED
    open_grid.data[13, 9:14] = OCCUPIED
    open_grid.data[9:14, 9] = OCCUPIED
    open_grid.data[9:14, 13] = OCCUPIED
    res = create_planner("A").plan(Costmap(open_grid, 0.0), (0, 0), (11, 11))
    assert not res.found
    assert res.reason == "no_path"
    assert res.expanded > 0


def test_blocked_goal_and_start_are_reported(open_grid):
    open_grid.data[3, 3] = OCCUPIED
    cm = Costmap(open_grid, 0.0)
    assert create_planner("A").plan(cm, (0, 0), (3, 3)).reason == "goal_blocked"
    assert create_planner("A").plan(cm, (3, 3), (0, 0)).reason == "start_blocked"


def test_diagonal_corner_cutting_forbidden(open_grid):
    open_grid.data[5, 6] = OCCUPIED
    open_grid.data[6, 5] = OCCUPIED
    res = create_planner("B").plan(Costmap(open_grid, 0.0), (5, 5), (6, 6))
    assert res.found
    assert len(res.cells) > 2


def test_start_equals_goal(open_grid):
    res = create_planner("A").plan(Costmap(open_grid, 0.0), (4, 4), (4, 4))
    assert res.found and res.cells == [(4, 4)] and res.cost == 0


def test_expansion_limit(open_grid):
    planner = create_planner("D")
    planner.max_expansions = 10
    res = planner.plan(Costmap(open_grid, 0.0), (0, 0), (29, 39))
    assert not res.found and res.reason == "expansion_limit"
