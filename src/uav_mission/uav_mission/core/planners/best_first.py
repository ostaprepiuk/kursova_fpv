import heapq
import itertools

from .base import GridPlanner, PlanResult


class BestFirstPlanner(GridPlanner):
    def __init__(self, name, neighbor_model, heuristic, weight=1.0, max_expansions=2_000_000):
        self.name = name
        self.neighbor_model = neighbor_model
        self.heuristic = heuristic
        self.weight = weight
        self.max_expansions = max_expansions

    def plan(self, costmap, start, goal):
        if costmap.is_blocked(*start):
            return PlanResult(False, reason="start_blocked")
        if costmap.is_blocked(*goal):
            return PlanResult(False, reason="goal_blocked")
        counter = itertools.count()
        g = {start: 0.0}
        parent = {start: None}
        closed = set()
        heap = [(self.weight * self.heuristic(start, goal), next(counter), start)]
        expanded = 0
        while heap:
            _, _, cell = heapq.heappop(heap)
            if cell in closed:
                continue
            closed.add(cell)
            expanded += 1
            if cell == goal:
                return PlanResult(True, self._reconstruct(parent, goal), expanded, g[goal])
            if expanded > self.max_expansions:
                return PlanResult(False, expanded=expanded, reason="expansion_limit")
            for nxt, step in self.neighbor_model.neighbors(costmap, cell):
                if nxt in closed:
                    continue
                cost = g[cell] + step
                if cost < g.get(nxt, float("inf")):
                    g[nxt] = cost
                    parent[nxt] = cell
                    heapq.heappush(heap, (cost + self.weight * self.heuristic(nxt, goal), next(counter), nxt))
        return PlanResult(False, expanded=expanded, reason="no_path")

    @staticmethod
    def _reconstruct(parent, goal):
        cells = []
        cell = goal
        while cell is not None:
            cells.append(cell)
            cell = parent[cell]
        cells.reverse()
        return cells
