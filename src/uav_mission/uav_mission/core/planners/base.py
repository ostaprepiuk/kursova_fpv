from dataclasses import dataclass, field


@dataclass
class PlanResult:
    found: bool
    cells: list = field(default_factory=list)
    expanded: int = 0
    cost: float = 0.0
    reason: str = ""

    @property
    def straight_moves(self):
        return sum(1 for a, b in zip(self.cells, self.cells[1:]) if a[0] == b[0] or a[1] == b[1])

    @property
    def diagonal_moves(self):
        return sum(1 for a, b in zip(self.cells, self.cells[1:]) if a[0] != b[0] and a[1] != b[1])


class GridPlanner:
    name = "base"

    def plan(self, costmap, start, goal):
        raise NotImplementedError
