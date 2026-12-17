from .best_first import BestFirstPlanner
from .heuristics import HEURISTICS
from .neighbors import FOUR_CONNECTED, EIGHT_CONNECTED

PLANNER_SPECS = {
    "A": ("astar_manhattan_4", FOUR_CONNECTED, "manhattan", 1.0),
    "B": ("astar_diagonal_8", EIGHT_CONNECTED, "diagonal", 1.0),
    "C": ("weighted_astar_diagonal_8", EIGHT_CONNECTED, "diagonal", 1.5),
    "D": ("dijkstra_8", EIGHT_CONNECTED, "none", 0.0),
}

ALIASES = {spec[0]: code for code, spec in PLANNER_SPECS.items()}


def available_planners():
    return sorted(PLANNER_SPECS)


def create_planner(code, weight=None):
    key = ALIASES.get(code, code)
    if key not in PLANNER_SPECS:
        raise ValueError(f"unknown planner '{code}', expected one of {available_planners()}")
    name, neighbors, heuristic, default_weight = PLANNER_SPECS[key]
    w = default_weight if weight is None or key == "D" else float(weight)
    return BestFirstPlanner(name, neighbors, HEURISTICS[heuristic], w)
