import math

import pytest

from uav_mission.core.geometry import Point
from uav_mission.core.path_builder import PathBuilder
from uav_mission.core.planners import create_planner
from uav_mission.mission.controller import MissionController, MissionConfig, MissionIO, Telemetry, GUIDED, LAND
from uav_mission.mission.follower import FollowerConfig
from uav_mission.mission.state import MissionState

R06 = [(5.2, 0.2), (7.8, -0.1), (8.2, 0.8), (5.8, 1.4), (4.0, 0.5)]


class FakeIO(MissionIO):
    def __init__(self):
        self.velocity = (0.0, 0.0, 0.0)
        self.requests = []
        self.goals = []
        self.events = []
        self.states = []

    def send_velocity(self, vx, vy, vz):
        self.velocity = (vx, vy, vz)

    def request_mode(self, mode):
        self.requests.append(("mode", mode))

    def request_arm(self):
        self.requests.append(("arm", None))

    def request_takeoff(self, altitude):
        self.requests.append(("takeoff", altitude))

    def publish_goal(self, request_id, point):
        self.goals.append((request_id, point))

    def emit(self, event, **data):
        self.events.append((event, data))

    def state_changed(self, state):
        self.states.append(state)

    def names(self):
        return [e for e, _ in self.events]


class KinematicSim:
    def __init__(self, grid, margin=0.5, start=Point(7.0, -1.85), obstacles=()):
        self.io = FakeIO()
        cfg = MissionConfig(route=R06, follower=FollowerConfig(max_speed=0.5), required_inputs=("odom",))
        self.ctrl = MissionController(cfg, self.io)
        self.builder = PathBuilder(create_planner("A"), margin)
        self.grid = grid
        self.obstacles = list(obstacles)
        self.t = Telemetry(position=start, altitude=0.0, armed=False, services_ready=True)
        self.now = 0.0
        self.answered = 0
        self.goal_seen = 0

    def run(self, max_time=600.0, dt=0.1, hook=None):
        while self.now < max_time and not self.ctrl.finished:
            self.ctrl.touch("odom", self.now)
            self._answer_requests()
            self._answer_goals()
            if hook:
                hook(self)
            self.ctrl.step(self.now, self.t)
            vx, vy, vz = self.io.velocity
            if self.t.armed and self.ctrl.state not in (MissionState.TAKEOFF, MissionState.LANDING, MissionState.FAILSAFE):
                self.t.position = Point(self.t.position.x + vx * dt, self.t.position.y + vy * dt)
                self.t.speed = math.hypot(vx, vy)
            if self.ctrl.state == MissionState.CLIMB:
                self.t.altitude = min(1.5, self.t.altitude + 0.5 * dt)
            if self.ctrl.state in (MissionState.LANDING, MissionState.FAILSAFE):
                self.t.altitude = max(0.0, self.t.altitude - 0.5 * dt)
                if self.t.altitude == 0.0:
                    self.t.armed = False
            self.now += dt
        return self.ctrl

    def _answer_requests(self):
        while self.answered < len(self.io.requests):
            name, value = self.io.requests[self.answered]
            self.answered += 1
            if name == "mode" and value == LAND:
                self.ctrl.on_request_result(self.now, "land", True)
                continue
            if name == "arm":
                self.t.armed = True
            self.ctrl.on_request_result(self.now, name, True)

    def _answer_goals(self):
        while self.goal_seen < len(self.io.goals):
            rid, goal = self.io.goals[self.goal_seen]
            self.goal_seen += 1
            pos = self.t.position
            plan, _ = self.builder.plan(self.grid, (pos.x, pos.y), (goal.x, goal.y), self.obstacles)
            self.ctrl.on_plan(self.now, rid, plan.found, plan.points)


def test_full_mission_reaches_all_waypoints(maze_grid):
    sim = KinematicSim(maze_grid)
    ctrl = sim.run()
    assert ctrl.state == MissionState.DONE
    assert ctrl.result == "success"
    errors = [d["error"] for e, d in sim.io.events if e == "waypoint_reached"]
    assert len(errors) == 5
    assert all(e <= 0.2 for e in errors)
    assert ("mode", GUIDED) in sim.io.requests and ("mode", LAND) in sim.io.requests
    assert sim.io.names().count("waypoint_reached") == 5


def test_blocked_path_triggers_hold_and_replan(maze_grid):
    sim = KinematicSim(maze_grid)
    fired = {"done": False}

    def hook(s):
        if not fired["done"] and s.ctrl.state == MissionState.FOLLOW and s.ctrl.tracker.index == 1 and s.t.position.x < 1.4:
            fired["done"] = True
            s.obstacles = [(0.5 + dx * 0.05, -1.95 + dy * 0.05) for dx in range(-4, 5) for dy in range(-4, 5)]
            s.ctrl.on_path_blocked(s.now)
            s.ctrl._request_replan()

    ctrl = sim.run(hook=hook)
    assert fired["done"]
    assert ctrl.result == "success"
    assert "path_blocked" in sim.io.names()
    assert "replanned" in sim.io.names()
    assert MissionState.HOLD_REPLAN in sim.io.states


def test_plan_failure_leads_to_failsafe(maze_grid):
    sim = KinematicSim(maze_grid)
    sim.ctrl.config.replan_timeout = 3.0
    sim.builder = PathBuilder(create_planner("A"), 3.0)
    ctrl = sim.run(max_time=200)
    assert ctrl.state == MissionState.FAILSAFE
    assert ctrl.result.startswith("failsafe:no_path_timeout")
    assert ("mode", LAND) in sim.io.requests


def test_unexpected_disarm_is_failsafe(maze_grid):
    sim = KinematicSim(maze_grid)

    def hook(s):
        if s.ctrl.state == MissionState.FOLLOW:
            s.t.armed = False

    ctrl = sim.run(hook=hook, max_time=100)
    assert ctrl.result == "failsafe:unexpected_disarm"


def test_request_failure_and_timeout():
    io = FakeIO()
    ctrl = MissionController(MissionConfig(route=R06, required_inputs=("odom",), request_timeout=2.0), io)
    t = Telemetry(position=Point(0, 0), services_ready=True)
    ctrl.touch("odom", 0.0)
    ctrl.step(0.0, t)
    assert ctrl.state == MissionState.SET_GUIDED
    ctrl.touch("odom", 3.0)
    ctrl.step(3.0, t)
    assert ctrl.state == MissionState.FAILSAFE and "request_timeout:mode" in ctrl.hold_reason


def test_arm_is_retried_before_failsafe():
    io = FakeIO()
    ctrl = MissionController(MissionConfig(route=R06, required_inputs=("odom",), arm_retries=2, retry_delay=1.0), io)
    t = Telemetry(position=Point(0, 0), services_ready=True)
    ctrl.touch("odom", 0.0)
    ctrl.step(0.0, t)
    ctrl.on_request_result(0.1, "mode", True)
    ctrl.on_request_result(0.2, "arm", False)
    assert ctrl.state == MissionState.ARMING
    ctrl.touch("odom", 1.5)
    ctrl.step(1.5, t)
    assert io.requests.count(("arm", None)) == 2
    ctrl.on_request_result(1.6, "arm", True)
    assert ctrl.state == MissionState.TAKEOFF
    assert io.names().count("arm_retry") == 1


def test_rejected_arm_goes_failsafe():
    io = FakeIO()
    ctrl = MissionController(MissionConfig(route=R06, required_inputs=("odom",), arm_retries=0), io)
    t = Telemetry(position=Point(0, 0), services_ready=True)
    ctrl.touch("odom", 0.0)
    ctrl.step(0.0, t)
    ctrl.on_request_result(0.1, "mode", True)
    ctrl.on_request_result(0.2, "arm", False)
    assert ctrl.state == MissionState.FAILSAFE
    assert ctrl.hold_reason == "request_failed:arm"


def test_waits_until_inputs_are_fresh():
    io = FakeIO()
    ctrl = MissionController(MissionConfig(route=R06, required_inputs=("odom", "scan")), io)
    t = Telemetry(position=Point(0, 0), services_ready=True)
    ctrl.touch("odom", 0.0)
    ctrl.step(0.0, t)
    assert ctrl.state == MissionState.WAIT_READY
    ctrl.touch("scan", 0.0)
    ctrl.step(0.1, t)
    assert ctrl.state == MissionState.SET_GUIDED


def test_stale_odometry_in_flight_is_failsafe(maze_grid):
    sim = KinematicSim(maze_grid)

    def hook(s):
        if s.ctrl.state == MissionState.FOLLOW:
            s.ctrl.safety.stamps["odom"] = -100.0

    orig = sim.ctrl.touch
    sim.ctrl.touch = lambda name, now: None if sim.ctrl.state == MissionState.FOLLOW else orig(name, now)
    ctrl = sim.run(hook=hook, max_time=100)
    assert ctrl.result.startswith("failsafe:stale_input")


def test_stale_plan_ids_are_ignored():
    io = FakeIO()
    ctrl = MissionController(MissionConfig(route=R06, required_inputs=("odom",)), io)
    ctrl.state = MissionState.REQUEST_PATH
    ctrl.request_id = 3
    ctrl.on_plan(0.0, 2, True, [Point(0, 0), Point(1, 0)])
    assert ctrl.state == MissionState.REQUEST_PATH
    ctrl.on_plan(0.0, 3, True, [Point(0, 0), Point(1, 0)])
    assert ctrl.state == MissionState.FOLLOW


def test_disarm_before_first_armed_status_is_not_failure():
    io = FakeIO()
    ctrl = MissionController(MissionConfig(route=R06, required_inputs=("odom",)), io)
    ctrl.state = MissionState.CLIMB
    ctrl.touch("odom", 0.0)
    t = Telemetry(position=Point(0, 0), armed=False, services_ready=True)
    ctrl.step(0.1, t)
    assert ctrl.state == MissionState.CLIMB
    t.armed = True
    ctrl.step(0.2, t)
    t.armed = False
    ctrl.step(0.3, t)
    assert ctrl.state == MissionState.FAILSAFE
