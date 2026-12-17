import math
from dataclasses import dataclass, field

from ..core.geometry import Point
from .follower import PathFollower, FollowerConfig, VelocityCommand
from .route import Route, WaypointTracker
from .safety import SafetyMonitor, SafetyConfig
from .state import MissionState

GUIDED = 4
LAND = 9


@dataclass
class MissionConfig:
    route: list
    altitude: float = 1.5
    altitude_tolerance: float = 0.15
    tolerance: float = 0.20
    settle_time: float = 1.0
    stop_speed: float = 0.15
    vertical_gain: float = 0.8
    vertical_limit: float = 0.5
    takeoff_timeout: float = 60.0
    segment_timeout: float = 150.0
    mission_timeout: float = 900.0
    replan_timeout: float = 20.0
    landing_timeout: float = 60.0
    request_timeout: float = 10.0
    arm_retries: int = 5
    retry_delay: float = 2.0
    required_inputs: tuple = ("odom", "scan", "status", "map")
    follower: FollowerConfig = field(default_factory=FollowerConfig)
    safety: SafetyConfig = field(default_factory=SafetyConfig)


@dataclass
class Telemetry:
    position: Point = None
    altitude: float = 0.0
    yaw: float = 0.0
    speed: float = 0.0
    armed: bool = False
    services_ready: bool = False
    scan: object = None


class MissionIO:
    def send_velocity(self, vx, vy, vz):
        raise NotImplementedError

    def request_mode(self, mode):
        raise NotImplementedError

    def request_arm(self):
        raise NotImplementedError

    def request_takeoff(self, altitude):
        raise NotImplementedError

    def publish_goal(self, request_id, point):
        raise NotImplementedError

    def emit(self, event, **data):
        raise NotImplementedError

    def state_changed(self, state):
        raise NotImplementedError


class MissionController:
    def __init__(self, config, io):
        self.config = config
        self.io = io
        self.route = Route(config.route)
        self.follower = PathFollower(config.follower)
        self.safety = SafetyMonitor(config.safety)
        self.state = MissionState.WAIT_READY
        self.entered_at = 0.0
        self.start = None
        self.tracker = None
        self.pending = None
        self.pending_since = 0.0
        self.request_id = 0
        self.accepted_plan = 0
        self.mission_started = None
        self.segment_started = None
        self.hold_reason = ""
        self.result = None
        self.arm_attempts = 0
        self.armed_seen = False
        self.retry_at = None
        self.handlers = {
            MissionState.WAIT_READY: self._wait_ready,
            MissionState.SET_GUIDED: self._await_request,
            MissionState.ARMING: self._await_request,
            MissionState.TAKEOFF: self._await_request,
            MissionState.CLIMB: self._climb,
            MissionState.REQUEST_PATH: self._request_path,
            MissionState.FOLLOW: self._follow,
            MissionState.SETTLE: self._settle,
            MissionState.HOLD_REPLAN: self._hold_replan,
            MissionState.LANDING: self._landing,
            MissionState.DONE: self._idle,
            MissionState.FAILSAFE: self._failsafe,
        }

    @property
    def finished(self):
        return self.state in (MissionState.DONE,) or (self.state == MissionState.FAILSAFE and self.result is not None)

    def touch(self, name, now):
        self.safety.touch(name, now)

    def transition(self, state, now, **info):
        if state == self.state:
            return
        self.io.emit("state", previous=self.state.value, current=state.value, **info)
        self.state = state
        self.entered_at = now
        self.io.state_changed(state)

    def time_in_state(self, now):
        return now - self.entered_at

    def step(self, now, telemetry):
        if telemetry.armed and self.state not in (MissionState.WAIT_READY, MissionState.SET_GUIDED):
            self.armed_seen = True
        if self.state.airborne or self.state == MissionState.LANDING:
            if self.armed_seen and not telemetry.armed and self.state != MissionState.LANDING:
                self.fail(now, "unexpected_disarm")
            if self.mission_started is not None and now - self.mission_started > self.config.mission_timeout:
                self.fail(now, "mission_timeout")
        if self.state.airborne:
            stale = self.safety.stale(self.config.required_inputs, now)
            if stale:
                self.fail(now, "stale_input:" + ",".join(stale))
        self.handlers[self.state](now, telemetry)

    def fail(self, now, reason):
        if self.state in (MissionState.FAILSAFE, MissionState.DONE):
            return
        self.io.send_velocity(0.0, 0.0, 0.0)
        self.io.emit("failsafe", reason=reason)
        self.hold_reason = reason
        self.transition(MissionState.FAILSAFE, now, reason=reason)
        self.pending = "land"
        self.io.request_mode(LAND)

    def _wait_ready(self, now, t):
        if not t.services_ready or t.position is None:
            return
        if self.safety.stale(self.config.required_inputs, now):
            return
        self.start = t.position
        self.tracker = WaypointTracker(self.route.resolve(self.start), self.config.tolerance)
        self.io.emit(
            "mission_loaded",
            start=[self.start.x, self.start.y],
            targets=[[w.target.x, w.target.y] for w in self.tracker.waypoints],
        )
        self.pending = "mode"
        self.pending_since = now
        self.transition(MissionState.SET_GUIDED, now)
        self.io.request_mode(GUIDED)

    def _await_request(self, now, t):
        if self.retry_at is not None and now >= self.retry_at:
            self.retry_at = None
            self.pending_since = now
            self.io.request_arm()
            return
        if self.retry_at is None and self.pending and now - self.pending_since > self.config.request_timeout:
            self.fail(now, f"request_timeout:{self.pending}")

    def on_request_result(self, now, name, ok):
        if name == "land":
            self.io.emit("land_requested", ok=ok)
            return
        if not ok and name == "arm" and self.state == MissionState.ARMING and self.arm_attempts < self.config.arm_retries:
            self.arm_attempts += 1
            self.retry_at = now + self.config.retry_delay
            self.io.emit("arm_retry", attempt=self.arm_attempts)
            return
        if not ok:
            self.fail(now, f"request_failed:{name}")
            return
        self.pending_since = now
        if name == "mode" and self.state == MissionState.SET_GUIDED:
            self.pending = "arm"
            self.transition(MissionState.ARMING, now)
            self.io.request_arm()
        elif name == "arm" and self.state == MissionState.ARMING:
            self.pending = "takeoff"
            self.transition(MissionState.TAKEOFF, now)
            self.io.request_takeoff(self.config.altitude)
        elif name == "takeoff" and self.state == MissionState.TAKEOFF:
            self.pending = None
            self.mission_started = now
            self.io.emit("takeoff_started")
            self.transition(MissionState.CLIMB, now)

    def _vz(self, t):
        err = self.config.altitude - t.altitude
        return max(-self.config.vertical_limit, min(self.config.vertical_limit, self.config.vertical_gain * err))

    def _climb(self, now, t):
        if t.altitude >= self.config.altitude - self.config.altitude_tolerance:
            self.io.emit("altitude_reached", altitude=t.altitude)
            self._request_new_path(now)
        elif self.time_in_state(now) > self.config.takeoff_timeout:
            self.fail(now, "takeoff_timeout")

    def _request_new_path(self, now):
        self.request_id += 1
        self.follower.set_path([])
        self.segment_started = now
        self.io.publish_goal(self.request_id, self.tracker.current.target)
        self.transition(MissionState.REQUEST_PATH, now, waypoint=self.tracker.index, request_id=self.request_id)

    def _request_replan(self):
        self.request_id += 1
        self.io.publish_goal(self.request_id, self.tracker.current.target)

    def on_plan(self, now, plan_id, found, points, cause="goal"):
        if self.state not in (MissionState.REQUEST_PATH, MissionState.HOLD_REPLAN, MissionState.FOLLOW):
            return
        if plan_id < self.request_id:
            return
        if not found:
            self.io.emit("plan_failed", plan_id=plan_id)
            if self.state == MissionState.FOLLOW:
                self._hold(now, "no_path")
            return
        self.accepted_plan = plan_id
        self.follower.set_path(points)
        if self.state == MissionState.REQUEST_PATH:
            self.transition(MissionState.FOLLOW, now, plan_id=plan_id)
        elif self.state == MissionState.FOLLOW and cause == "blocked":
            self.io.emit("path_blocked", waypoint=self.tracker.index)
            self._hold(now, "path_blocked", clear=False)

    def on_path_blocked(self, now):
        if self.state == MissionState.FOLLOW:
            self.io.emit("path_blocked", waypoint=self.tracker.index)
            self._hold(now, "path_blocked")

    def _hold(self, now, reason, clear=True):
        self.io.send_velocity(0.0, 0.0, 0.0)
        self.hold_reason = reason
        if clear:
            self.follower.set_path([])
        self.transition(MissionState.HOLD_REPLAN, now, reason=reason)

    def _request_path(self, now, t):
        self.io.send_velocity(0.0, 0.0, self._vz(t))
        if self.time_in_state(now) > self.config.replan_timeout:
            self.fail(now, "no_path_timeout")

    def _hold_replan(self, now, t):
        self.io.send_velocity(0.0, 0.0, self._vz(t))
        if self.follower.has_path and self.time_in_state(now) >= 0.5 and t.speed < self.config.stop_speed:
            self.io.emit("replanned", plan_id=self.accepted_plan, reason=self.hold_reason)
            self.transition(MissionState.FOLLOW, now, plan_id=self.accepted_plan)
        elif self.time_in_state(now) > self.config.replan_timeout:
            self.fail(now, "replan_timeout")

    def _follow(self, now, t):
        target = self.tracker.current.target
        if self.tracker.reached(t.position):
            self.io.send_velocity(0.0, 0.0, self._vz(t))
            self.transition(MissionState.SETTLE, now, waypoint=self.tracker.index)
            return
        if now - self.segment_started > self.config.segment_timeout:
            self.fail(now, "segment_timeout")
            return
        cmd = self.follower.command(t.position, target)
        verdict = self.safety.evaluate(now, (), t.scan, (cmd.vx, cmd.vy), t.yaw)
        if not verdict.ok and verdict.action == "stop":
            self.io.emit("obstacle_stop", reason=verdict.reason)
            self._hold(now, verdict.reason)
            self._request_replan()
            return
        self.io.send_velocity(cmd.vx, cmd.vy, self._vz(t))

    def _settle(self, now, t):
        self.io.send_velocity(0.0, 0.0, self._vz(t))
        if self.time_in_state(now) < self.config.settle_time:
            return
        if t.position.distance_to(self.tracker.current.target) > self.config.tolerance * 1.5:
            self.transition(MissionState.FOLLOW, now)
            return
        index = self.tracker.index
        error = self.tracker.confirm(t.position)
        self.io.emit("waypoint_reached", index=index, error=error, position=[t.position.x, t.position.y])
        if self.tracker.finished:
            self.pending = "land"
            self.transition(MissionState.LANDING, now)
            self.io.request_mode(LAND)
        else:
            self._request_new_path(now)

    def _landing(self, now, t):
        if not t.armed and self.time_in_state(now) > 1.0:
            self.result = "success"
            self.io.emit("landed", position=[t.position.x, t.position.y], result="success")
            self.transition(MissionState.DONE, now)
        elif self.time_in_state(now) > self.config.landing_timeout:
            self.fail(now, "landing_timeout")

    def _failsafe(self, now, t):
        self.io.send_velocity(0.0, 0.0, 0.0)
        if self.result is None and (not t.armed or self.time_in_state(now) > self.config.landing_timeout):
            self.result = "failsafe:" + self.hold_reason
            self.io.emit("landed", position=[t.position.x, t.position.y] if t.position else None, result=self.result)

    def _idle(self, now, t):
        pass
