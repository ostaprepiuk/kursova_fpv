import math
from collections import deque


class ScanObstacleLayer:
    def __init__(self, memory_seconds=3.0, min_range=0.2, max_range=6.0, resolution=0.05):
        self.memory_seconds = memory_seconds
        self.min_range = min_range
        self.max_range = max_range
        self.resolution = resolution
        self.frames = deque()

    def add_scan(self, now, x, y, yaw, angle_min, angle_increment, ranges):
        pts = set()
        for i, r in enumerate(ranges):
            if not math.isfinite(r) or r < self.min_range or r > self.max_range:
                continue
            a = yaw + angle_min + i * angle_increment
            px = x + r * math.cos(a)
            py = y + r * math.sin(a)
            pts.add((round(px / self.resolution), round(py / self.resolution)))
        self.frames.append((now, pts))
        self.prune(now)

    def prune(self, now):
        while self.frames and now - self.frames[0][0] > self.memory_seconds:
            self.frames.popleft()

    def points(self):
        cells = set()
        for _, pts in self.frames:
            cells |= pts
        return [(cx * self.resolution, cy * self.resolution) for cx, cy in cells]
