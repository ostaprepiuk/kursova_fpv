import math

import numpy as np

FREE = 0
OCCUPIED = 100
UNKNOWN = -1


class GridMap:
    def __init__(self, data, resolution, origin_x, origin_y):
        self.data = np.asarray(data, dtype=np.int16)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)

    @classmethod
    def empty(cls, width, height, resolution, origin_x, origin_y, value=UNKNOWN):
        return cls(np.full((height, width), value, dtype=np.int16), resolution, origin_x, origin_y)

    @classmethod
    def from_flat(cls, flat, width, height, resolution, origin_x, origin_y):
        return cls(np.asarray(flat, dtype=np.int16).reshape(height, width), resolution, origin_x, origin_y)

    @property
    def width(self):
        return self.data.shape[1]

    @property
    def height(self):
        return self.data.shape[0]

    def world_to_cell(self, x, y):
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        return row, col

    def cell_to_world(self, row, col):
        return (
            self.origin_x + (col + 0.5) * self.resolution,
            self.origin_y + (row + 0.5) * self.resolution,
        )

    def inside(self, row, col):
        return 0 <= row < self.height and 0 <= col < self.width

    def value(self, row, col):
        if not self.inside(row, col):
            return UNKNOWN
        return int(self.data[row, col])

    def copy(self):
        return GridMap(self.data.copy(), self.resolution, self.origin_x, self.origin_y)

    def expanded_to(self, points, margin):
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        x0 = min([self.origin_x] + [x - margin for x in xs])
        y0 = min([self.origin_y] + [y - margin for y in ys])
        x1 = max([self.origin_x + self.width * self.resolution] + [x + margin for x in xs])
        y1 = max([self.origin_y + self.height * self.resolution] + [y + margin for y in ys])
        shift_col = int(round((self.origin_x - x0) / self.resolution))
        shift_row = int(round((self.origin_y - y0) / self.resolution))
        width = max(self.width + shift_col, int(math.ceil((x1 - x0) / self.resolution)))
        height = max(self.height + shift_row, int(math.ceil((y1 - y0) / self.resolution)))
        if shift_col == 0 and shift_row == 0 and width == self.width and height == self.height:
            return self.copy()
        data = np.full((height, width), UNKNOWN, dtype=np.int16)
        data[shift_row:shift_row + self.height, shift_col:shift_col + self.width] = self.data
        return GridMap(
            data,
            self.resolution,
            self.origin_x - shift_col * self.resolution,
            self.origin_y - shift_row * self.resolution,
        )

    def mark_points(self, points, value=OCCUPIED):
        for x, y in points:
            row, col = self.world_to_cell(x, y)
            if self.inside(row, col):
                self.data[row, col] = value
