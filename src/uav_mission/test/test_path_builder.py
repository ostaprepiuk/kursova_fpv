import pytest

from uav_mission.core.geometry import Point
from uav_mission.core.path_builder import PathBuilder, path_blocked
from uav_mission.core.planners import create_planner
from uav_mission.mission.route import Route

R06 = [(5.2, 0.2), (7.8, -0.1), (8.2, 0.8), (5.8, 1.4), (4.0, 0.5)]
START = Point(7.0, -1.85)


def builder(margin=0.5, mode="until_stable"):
    return PathBuilder(create_planner("A"), margin, mode)


@pytest.mark.parametrize("margin", [0.4, 0.5, 0.6])
def test_route_r06_is_feasible_in_maze(maze_grid, margin):
    b = builder(margin)
    pos = START
    for wp in Route(R06).resolve(START):
        plan, _ = b.plan(maze_grid, (pos.x, pos.y), (wp.target.x, wp.target.y))
        assert plan.found, (wp, plan.reason)
        assert plan.points[0] == pos and plan.points[-1] == wp.target
        pos = wp.target


def test_static_obstacle_forces_detour(maze_grid):
    a = (-1.2, -2.65)
    g = (1.2, -3.25)
    b = builder(0.5)
    clear, _ = b.plan(maze_grid, a, g)
    obstacle = [(0.0 + dx * 0.05, -2.95 + dy * 0.05) for dx in range(-4, 5) for dy in range(-4, 5)]
    detour, cm = b.plan(maze_grid, a, g, obstacle)
    assert detour.found
    assert detour.length > clear.length
    assert not path_blocked(cm, detour.points)
    assert path_blocked(cm, clear.points)


def test_summary_contains_required_metrics(maze_grid):
    plan, _ = builder().plan(maze_grid, (7.0, -1.85), (1.8, -2.05))
    s = plan.summary()
    for key in ("length_m", "planning_time_ms", "expanded", "straight_moves", "diagonal_moves", "turns"):
        assert key in s
    assert s["diagonal_moves"] == 0
    assert s["length_m"] == pytest.approx(Point(7.0, -1.85).distance_to(Point(1.8, -2.05)), abs=0.05)


def test_goal_inside_wall_is_rejected(maze_grid):
    plan, _ = builder().plan(maze_grid, (7.0, -1.85), (3.0, -1.0))
    assert not plan.found and plan.reason == "goal_blocked"


def test_unreachable_goal_reported(maze_grid):
    plan, _ = builder().plan(maze_grid, (7.0, -1.85), (7.0, 8.5))
    assert plan.found
    plan, _ = PathBuilder(create_planner("A"), 1.6).plan(maze_grid, (7.0, -2.5), (-2.5, 5.5))
    assert not plan.found


def test_planning_outside_known_map_uses_unknown_cells(unknown_grid):
    plan, cm = builder(0.3).plan(unknown_grid, (1.0, 1.0), (6.0, 5.0))
    assert plan.found
    assert cm.grid.width >= unknown_grid.width


def test_smoothing_modes_change_waypoint_count(maze_grid):
    counts = {}
    for mode in ("none", "single", "until_stable"):
        plan, _ = builder(0.5, mode).plan(maze_grid, (1.8, -2.05), (-1.2, -2.65))
        counts[mode] = len(plan.points)
    assert counts["none"] >= counts["single"] >= counts["until_stable"]


def test_start_inside_inflated_zone_is_not_blocking(open_grid):
    from uav_mission.core.costmap import Costmap
    from uav_mission.core.grid import OCCUPIED
    open_grid.data[10, 10] = OCCUPIED
    cm = Costmap(open_grid, 0.3)
    escape = [Point(1.05, 1.15), Point(1.05, 2.5), Point(3.5, 2.5)]
    assert not path_blocked(cm, escape)
    through = [Point(0.5, 1.05), Point(2.0, 1.05)]
    assert path_blocked(cm, through)
