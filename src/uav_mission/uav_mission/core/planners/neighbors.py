import math

FOUR = ((-1, 0), (1, 0), (0, -1), (0, 1))
EIGHT = FOUR + ((-1, -1), (-1, 1), (1, -1), (1, 1))
SQRT2 = math.sqrt(2.0)


class NeighborModel:
    def __init__(self, moves):
        self.moves = moves

    def neighbors(self, costmap, cell):
        row, col = cell
        for dr, dc in self.moves:
            nxt = (row + dr, col + dc)
            if costmap.is_blocked(*nxt):
                continue
            if dr and dc and (costmap.is_blocked(row + dr, col) or costmap.is_blocked(row, col + dc)):
                continue
            step = SQRT2 if dr and dc else 1.0
            yield nxt, step * costmap.step_cost(*nxt)


FOUR_CONNECTED = NeighborModel(FOUR)
EIGHT_CONNECTED = NeighborModel(EIGHT)
