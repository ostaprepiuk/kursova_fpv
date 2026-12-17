import math
from dataclasses import dataclass

from ..core.geometry import Point, turn_angle


@dataclass
class FollowerConfig:
    max_speed: float = 0.5
    min_speed: float = 0.08
    approach_gain: float = 0.6
    corner_radius: float = 0.35
    corner_slowdown: float = 0.6
    lookahead: float = 0.6


@dataclass
class VelocityCommand:
    vx: float
    vy: float

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)

    @staticmethod
    def zero():
        return VelocityCommand(0.0, 0.0)


def approach_speed(distance, config):
    return max(config.min_speed, min(config.max_speed, config.approach_gain * distance))


class PathFollower:
    def __init__(self, config):
        self.config = config
        self.points = []
        self.segment = 0

    def set_path(self, points):
        self.points = list(points)
        self.segment = 1 if len(self.points) > 1 else 0

    @property
    def has_path(self):
        return len(self.points) >= 2

    def remaining_points(self):
        return self.points[max(self.segment - 1, 0):]

    def _advance(self, position):
        while self.segment < len(self.points) - 1:
            if position.distance_to(self.points[self.segment]) <= self.config.corner_radius:
                self.segment += 1
                continue
            a = self.points[self.segment - 1]
            b = self.points[self.segment]
            ab = (b.x - a.x, b.y - a.y)
            ap = (position.x - a.x, position.y - a.y)
            denom = ab[0] ** 2 + ab[1] ** 2
            if denom > 0 and (ap[0] * ab[0] + ap[1] * ab[1]) / denom >= 1.0:
                self.segment += 1
                continue
            break

    def command(self, position, goal):
        if not self.has_path:
            return VelocityCommand.zero()
        self._advance(position)
        target = self.points[self.segment]
        is_last = self.segment == len(self.points) - 1
        distance_goal = position.distance_to(goal)
        speed = approach_speed(distance_goal, self.config)
        if not is_last:
            nxt = self.points[self.segment + 1]
            angle = turn_angle(self.points[self.segment - 1], target, nxt)
            d_corner = position.distance_to(target)
            factor = 1.0 - self.config.corner_slowdown * (angle / math.pi)
            if d_corner < self.config.lookahead * 2:
                speed = min(speed, max(self.config.min_speed, self.config.max_speed * factor))
        dx = target.x - position.x
        dy = target.y - position.y
        d = math.hypot(dx, dy)
        if d < 1e-6:
            return VelocityCommand.zero()
        if is_last:
            speed = min(speed, approach_speed(d, self.config))
        return VelocityCommand(speed * dx / d, speed * dy / d)
