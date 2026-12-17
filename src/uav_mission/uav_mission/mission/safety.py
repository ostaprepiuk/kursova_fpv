import math
from dataclasses import dataclass


@dataclass
class SafetyConfig:
    data_timeout: float = 2.0
    stop_distance: float = 0.45
    critical_distance: float = 0.25
    front_half_angle: float = math.radians(40.0)
    min_valid_range: float = 0.15


@dataclass
class SafetyVerdict:
    ok: bool
    action: str = "none"
    reason: str = ""


class SafetyMonitor:
    def __init__(self, config):
        self.config = config
        self.stamps = {}

    def touch(self, name, now):
        self.stamps[name] = now

    def stale(self, names, now):
        return [n for n in names if now - self.stamps.get(n, -math.inf) > self.config.data_timeout]

    def valid_ranges(self, scan):
        out = []
        for i, r in enumerate(scan.ranges):
            if math.isfinite(r) and max(self.config.min_valid_range, scan.range_min) <= r <= scan.range_max:
                out.append((scan.angle_min + i * scan.angle_increment, r))
        return out

    def min_range(self, scan):
        rs = [r for _, r in self.valid_ranges(scan)]
        return min(rs) if rs else math.inf

    def min_range_towards(self, scan, direction, yaw):
        best = math.inf
        for angle, r in self.valid_ranges(scan):
            world = angle + yaw
            d = math.atan2(math.sin(world - direction), math.cos(world - direction))
            if abs(d) <= self.config.front_half_angle:
                best = min(best, r)
        return best

    def evaluate(self, now, required, scan=None, velocity=None, yaw=0.0):
        missing = self.stale(required, now)
        if missing:
            return SafetyVerdict(False, "failsafe", "stale:" + ",".join(missing))
        if scan is not None and velocity is not None and math.hypot(*velocity) > 0.05:
            direction = math.atan2(velocity[1], velocity[0])
            ahead = self.min_range_towards(scan, direction, yaw)
            if ahead < self.config.critical_distance:
                return SafetyVerdict(False, "stop", f"critical:{ahead:.2f}")
            if ahead < self.config.stop_distance:
                return SafetyVerdict(False, "stop", f"obstacle_ahead:{ahead:.2f}")
        return SafetyVerdict(True)
