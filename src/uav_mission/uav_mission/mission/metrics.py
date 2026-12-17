import math


class MissionMetrics:
    def __init__(self, min_valid_range=0.15):
        self.min_valid_range = min_valid_range
        self.flying = False
        self.takeoff_time = None
        self.landed_time = None
        self.distance = 0.0
        self.last_position = None
        self.min_obstacle_distance = math.inf
        self.waypoint_errors = {}
        self.plans = []
        self.replans = 0
        self.blocked_events = 0
        self.obstacle_stops = 0
        self.result = None
        self.trajectory = []

    def on_event(self, now, name, data):
        if name == "takeoff_started":
            self.flying = True
            self.takeoff_time = now
        elif name == "waypoint_reached":
            self.waypoint_errors[int(data["index"])] = float(data["error"])
        elif name == "path_blocked":
            self.blocked_events += 1
        elif name == "obstacle_stop":
            self.obstacle_stops += 1
        elif name == "replanned":
            self.replans += 1
        elif name == "landed":
            self.flying = False
            self.landed_time = now
            self.result = data.get("result")

    def on_position(self, now, x, y, z, record=True):
        if self.flying and self.last_position is not None:
            lx, ly = self.last_position
            step = math.hypot(x - lx, y - ly)
            if step < 2.0:
                self.distance += step
        self.last_position = (x, y)
        if record:
            self.trajectory.append((now, x, y, z))

    def on_scan(self, ranges, range_min, range_max):
        if not self.flying:
            return
        low = max(self.min_valid_range, range_min)
        for r in ranges:
            if math.isfinite(r) and low <= r <= range_max and r < self.min_obstacle_distance:
                self.min_obstacle_distance = r

    def on_plan(self, summary):
        self.plans.append(summary)

    def initial_plans(self):
        firsts = {}
        for p in self.plans:
            if p.get("cause", "goal") == "goal" and p.get("found") and p.get("waypoint") is not None:
                firsts.setdefault(p["waypoint"], p)
        return [firsts[k] for k in sorted(firsts)]

    def summary(self):
        initial = self.initial_plans()
        errors = [self.waypoint_errors[k] for k in sorted(self.waypoint_errors)]
        duration = (self.landed_time - self.takeoff_time) if self.takeoff_time is not None and self.landed_time is not None else None
        return {
            "result": self.result,
            "success": self.result == "success",
            "mission_time_s": round(duration, 2) if duration is not None else None,
            "planned_length_m": round(sum(p["length_m"] for p in initial), 3),
            "flown_distance_m": round(self.distance, 3),
            "planning_time_ms_total": round(sum(p["planning_time_ms"] for p in self.plans), 2),
            "planning_time_ms_mean": round(sum(p["planning_time_ms"] for p in self.plans) / len(self.plans), 2) if self.plans else None,
            "expanded_cells_initial": sum(p["expanded"] for p in initial),
            "expanded_cells_total": sum(p["expanded"] for p in self.plans),
            "straight_moves": sum(p["straight_moves"] for p in initial),
            "diagonal_moves": sum(p["diagonal_moves"] for p in initial),
            "turns": sum(p["turns"] for p in initial),
            "plans_total": len(self.plans),
            "replans": self.replans,
            "blocked_events": self.blocked_events,
            "obstacle_stops": self.obstacle_stops,
            "min_obstacle_distance_m": round(self.min_obstacle_distance, 3) if math.isfinite(self.min_obstacle_distance) else None,
            "waypoint_errors_m": [round(e, 3) for e in errors],
            "max_waypoint_error_m": round(max(errors), 3) if errors else None,
            "mean_waypoint_error_m": round(sum(errors) / len(errors), 3) if errors else None,
        }
