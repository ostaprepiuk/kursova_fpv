from dataclasses import dataclass

from ..core.geometry import Point


@dataclass(frozen=True)
class Waypoint:
    index: int
    target: Point
    offset: tuple


class Route:
    def __init__(self, offsets):
        if len(offsets) < 4:
            raise ValueError("route must contain at least four checkpoints")
        self.offsets = [tuple(map(float, o)) for o in offsets]

    @classmethod
    def from_flat(cls, flat):
        if len(flat) % 2:
            raise ValueError("flat route must contain pairs of values")
        return cls(list(zip(flat[0::2], flat[1::2])))

    def resolve(self, start):
        return [
            Waypoint(i, Point(start.x - dx, start.y - dy), (dx, dy))
            for i, (dx, dy) in enumerate(self.offsets)
        ]


class WaypointTracker:
    def __init__(self, waypoints, tolerance):
        self.waypoints = list(waypoints)
        self.tolerance = tolerance
        self.index = 0
        self.errors = []

    @property
    def current(self):
        return self.waypoints[self.index] if self.index < len(self.waypoints) else None

    @property
    def finished(self):
        return self.index >= len(self.waypoints)

    def distance(self, position):
        return position.distance_to(self.current.target)

    def reached(self, position):
        return self.current is not None and self.distance(position) <= self.tolerance

    def confirm(self, position):
        error = self.distance(position)
        self.errors.append((self.index, error))
        self.index += 1
        return error
