import math
from dataclasses import dataclass

BOX_TEMPLATE = (
    "<sdf version='1.9'><model name='{name}'><static>true</static><pose>{x} {y} {z} 0 0 0</pose>"
    "<link name='link'><collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>"
    "<visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
    "<material><diffuse>0.85 0.25 0.1 1</diffuse><ambient>0.85 0.25 0.1 1</ambient></material></visual></link></model></sdf>"
)


@dataclass(frozen=True)
class Obstacle:
    name: str
    x: float
    y: float
    size: float = 0.4
    height: float = 2.5
    trigger: str = "start"

    def sdf(self):
        return BOX_TEMPLATE.format(
            name=self.name, x=self.x, y=self.y, z=self.height / 2.0,
            sx=self.size, sy=self.size, sz=self.height,
        )


def spawn_command(obstacle, world="maze", timeout_ms=3000):
    sdf = obstacle.sdf().replace('"', '\\"')
    return [
        "gz", "service", "-s", f"/world/{world}/create",
        "--reqtype", "gz.msgs.EntityFactory",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", str(timeout_ms),
        "--req", f'sdf: "{sdf}" allow_renaming: true',
    ]


def parse_trigger(trigger):
    kind, _, value = str(trigger).partition(":")
    kind = kind.strip().lower()
    if kind == "start":
        return ("start", None)
    if kind == "waypoint":
        return ("waypoint", int(value))
    if kind == "time":
        return ("time", float(value))
    raise ValueError(f"unknown trigger '{trigger}'")


def build_obstacles(xs, ys, sizes, triggers, prefix="obstacle"):
    if not (len(xs) == len(ys) == len(sizes) == len(triggers)):
        raise ValueError("obstacle parameter lists must have equal length")
    return [
        Obstacle(f"{prefix}_{i}", float(x), float(y), float(s), trigger=str(t))
        for i, (x, y, s, t) in enumerate(zip(xs, ys, sizes, triggers))
    ]


class TriggerScheduler:
    def __init__(self, obstacles, delay=0.0):
        self.delay = delay
        self.waiting = list(obstacles)
        self.armed_at = {}
        self.postponed = []

    def due(self, now, takeoff_time=None, reached=(), position=None, clearance=0.0):
        ready = []
        self.postponed = []
        for ob in list(self.waiting):
            kind, value = parse_trigger(ob.trigger)
            fire = False
            if kind == "start":
                fire = True
            elif kind == "time" and takeoff_time is not None:
                fire = now - takeoff_time >= value
            elif kind == "waypoint" and value in reached:
                self.armed_at.setdefault(ob.name, now)
                fire = now - self.armed_at[ob.name] >= self.delay
            if fire and position is not None and clearance > 0:
                gap = math.hypot(position[0] - ob.x, position[1] - ob.y) - ob.size / 2.0
                if gap < clearance:
                    self.postponed.append(ob)
                    fire = False
            if fire:
                ready.append(ob)
                self.waiting.remove(ob)
        return ready
