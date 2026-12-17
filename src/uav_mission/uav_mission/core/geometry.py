import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Point:
    x: float
    y: float

    def distance_to(self, other):
        return math.hypot(other.x - self.x, other.y - self.y)


def polyline_length(points):
    return sum(a.distance_to(b) for a, b in zip(points, points[1:]))


def heading(a, b):
    return math.atan2(b.y - a.y, b.x - a.x)


def turn_angle(a, b, c):
    d = heading(b, c) - heading(a, b)
    return abs(math.atan2(math.sin(d), math.cos(d)))


def count_turns(points, min_angle=math.radians(5.0)):
    return sum(1 for a, b, c in zip(points, points[1:], points[2:]) if turn_angle(a, b, c) > min_angle)
