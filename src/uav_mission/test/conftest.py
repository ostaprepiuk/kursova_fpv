import json
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from uav_mission.core.grid import GridMap, FREE, OCCUPIED, UNKNOWN

HERE = os.path.dirname(__file__)


def rasterize_walls(walls, resolution=0.05, bounds=(-11.0, -11.0, 11.0, 11.0)):
    x0, y0, x1, y1 = bounds
    width = int(math.ceil((x1 - x0) / resolution))
    height = int(math.ceil((y1 - y0) / resolution))
    grid = GridMap.empty(width, height, resolution, x0, y0, FREE)
    for w in walls:
        r0, c0 = grid.world_to_cell(w["x0"], w["y0"])
        r1, c1 = grid.world_to_cell(w["x1"], w["y1"])
        grid.data[max(r0, 0):r1 + 1, max(c0, 0):c1 + 1] = OCCUPIED
    return grid


@pytest.fixture(scope="session")
def maze_walls():
    with open(os.path.join(HERE, "maze_walls.json")) as f:
        return json.load(f)


@pytest.fixture
def maze_grid(maze_walls):
    return rasterize_walls(maze_walls)


@pytest.fixture
def open_grid():
    return GridMap.empty(40, 30, 0.1, 0.0, 0.0, FREE)


@pytest.fixture
def unknown_grid():
    return GridMap.empty(40, 30, 0.1, 0.0, 0.0, UNKNOWN)


class FakeScan:
    def __init__(self, ranges, angle_min=-math.pi, range_min=0.08, range_max=10.0):
        self.ranges = list(ranges)
        self.angle_min = angle_min
        self.angle_increment = 2 * math.pi / len(self.ranges)
        self.range_min = range_min
        self.range_max = range_max


@pytest.fixture
def make_scan():
    return FakeScan


