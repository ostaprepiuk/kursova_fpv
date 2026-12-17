import time
from dataclasses import dataclass, field

from .costmap import Costmap
from .geometry import Point, count_turns, polyline_length
from .line_of_sight import supercover
from .smoothing import smooth


@dataclass
class PathPlan:
    found: bool
    points: list = field(default_factory=list)
    raw_cells: list = field(default_factory=list)
    expanded: int = 0
    planning_time_ms: float = 0.0
    straight_moves: int = 0
    diagonal_moves: int = 0
    smoothing_iterations: int = 0
    reason: str = ""

    @property
    def length(self):
        return polyline_length(self.points)

    @property
    def turns(self):
        return count_turns(self.points)

    def summary(self):
        return {
            "found": self.found,
            "length_m": round(self.length, 3),
            "planning_time_ms": round(self.planning_time_ms, 2),
            "expanded": self.expanded,
            "straight_moves": self.straight_moves,
            "diagonal_moves": self.diagonal_moves,
            "turns": self.turns,
            "waypoints": len(self.points),
            "smoothing_iterations": self.smoothing_iterations,
            "reason": self.reason,
        }


class PathBuilder:
    def __init__(self, planner, safety_margin, smoothing_mode="until_stable", unknown_cost=3.0, snap_radius=0.6):
        self.planner = planner
        self.safety_margin = safety_margin
        self.smoothing_mode = smoothing_mode
        self.unknown_cost = unknown_cost
        self.snap_radius = snap_radius

    def build_costmap(self, grid, start, goal, extra_obstacles=()):
        work = grid.expanded_to([start, goal], 1.0)
        if extra_obstacles:
            work = work.expanded_to(list(extra_obstacles), 0.5)
            work.mark_points(extra_obstacles)
        return Costmap(work, self.safety_margin, self.unknown_cost)

    def plan(self, grid, start, goal, extra_obstacles=()):
        t0 = time.perf_counter()
        costmap = self.build_costmap(grid, start, goal, extra_obstacles)
        snap = int(round(self.snap_radius / costmap.resolution))
        s = costmap.nearest_free(*costmap.grid.world_to_cell(*start), snap)
        g = costmap.grid.world_to_cell(*goal)
        if s is None:
            return self._fail("start_blocked", t0), costmap
        if costmap.is_blocked(*g):
            return self._fail("goal_blocked", t0), costmap
        result = self.planner.plan(costmap, s, g)
        if not result.found:
            plan = self._fail(result.reason, t0)
            plan.expanded = result.expanded
            return plan, costmap
        waypoints, iterations = smooth(costmap, result.cells, self.smoothing_mode)
        points = [Point(*start)] + [Point(*costmap.grid.cell_to_world(r, c)) for r, c in waypoints[1:-1]] + [Point(*goal)]
        plan = PathPlan(
            True,
            points=points,
            raw_cells=result.cells,
            expanded=result.expanded,
            planning_time_ms=(time.perf_counter() - t0) * 1000.0,
            straight_moves=result.straight_moves,
            diagonal_moves=result.diagonal_moves,
            smoothing_iterations=iterations,
        )
        return plan, costmap

    @staticmethod
    def _fail(reason, t0):
        return PathPlan(False, planning_time_ms=(time.perf_counter() - t0) * 1000.0, reason=reason)


def path_blocked(costmap, points, from_index=0):
    cells = [costmap.grid.world_to_cell(p.x, p.y) for p in points[from_index:]]
    escaping = True
    for a, b in zip(cells, cells[1:]):
        for r, c in supercover(a, b):
            if costmap.is_blocked(r, c):
                if not escaping:
                    return True
            else:
                escaping = False
    return False
