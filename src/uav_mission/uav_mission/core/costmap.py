import math

import numpy as np

from .grid import GridMap, OCCUPIED, UNKNOWN


def disk_offsets(radius_cells):
    r = int(radius_cells)
    offsets = []
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc <= r * r:
                offsets.append((dr, dc))
    return offsets


def inflate(grid, radius, occupied_threshold=50):
    occupied = grid.data >= occupied_threshold
    radius_cells = int(math.ceil(radius / grid.resolution - 1e-9))
    blocked = occupied.copy()
    if radius_cells > 0:
        h, w = occupied.shape
        for dr, dc in disk_offsets(radius_cells):
            src = occupied[max(0, -dr):h - max(0, dr), max(0, -dc):w - max(0, dc)]
            blocked[max(0, dr):h - max(0, -dr), max(0, dc):w - max(0, -dc)] |= src
    return blocked


class Costmap:
    def __init__(self, grid, safety_margin, unknown_cost=3.0, occupied_threshold=50):
        self.grid = grid
        self.safety_margin = safety_margin
        self.unknown_cost = unknown_cost
        self.blocked = inflate(grid, safety_margin, occupied_threshold)
        self.unknown = grid.data == UNKNOWN

    @property
    def resolution(self):
        return self.grid.resolution

    def shape(self):
        return self.blocked.shape

    def is_blocked(self, row, col):
        if not self.grid.inside(row, col):
            return True
        return bool(self.blocked[row, col])

    def step_cost(self, row, col):
        if self.unknown[row, col]:
            return self.unknown_cost
        return 1.0

    def passable(self, row, col):
        return not self.is_blocked(row, col)

    def nearest_free(self, row, col, max_radius_cells):
        if self.passable(row, col):
            return row, col
        for r in range(1, max_radius_cells + 1):
            best = None
            for dr in range(-r, r + 1):
                for dc in (-r, r) if abs(dr) != r else range(-r, r + 1):
                    cand = (row + dr, col + dc)
                    if self.grid.inside(*cand) and self.passable(*cand):
                        d = dr * dr + dc * dc
                        if best is None or d < best[0]:
                            best = (d, cand)
            if best:
                return best[1]
        return None

    def to_occupancy(self):
        data = self.grid.data.copy()
        data[self.blocked & (data < 50)] = 99
        return data


def merge_obstacles(grid, points):
    merged = grid.expanded_to(points, 0.0) if points else grid.copy()
    merged.mark_points(points, OCCUPIED)
    return merged


def to_grid(occupancy_msg_like):
    info = occupancy_msg_like.info
    return GridMap.from_flat(
        occupancy_msg_like.data,
        info.width,
        info.height,
        info.resolution,
        info.origin.position.x,
        info.origin.position.y,
    )


