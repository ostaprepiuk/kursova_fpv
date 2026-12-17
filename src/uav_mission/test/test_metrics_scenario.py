import math

import pytest

from uav_mission.mission.metrics import MissionMetrics
from uav_mission.scenario.obstacles import Obstacle, spawn_command, parse_trigger, build_obstacles, TriggerScheduler


def plan(wp, length, cause="goal"):
    return {"found": True, "waypoint": wp, "cause": cause, "length_m": length, "planning_time_ms": 10.0,
            "expanded": 100, "straight_moves": 10, "diagonal_moves": 0, "turns": 1}


def test_metrics_summary():
    m = MissionMetrics()
    m.on_position(0.0, 0.0, 0.0, 0.0)
    m.on_event(1.0, "takeoff_started", {})
    m.on_position(2.0, 0.3, 0.4, 1.5)
    m.on_position(3.0, 0.6, 0.8, 1.5)
    m.on_position(3.1, 30.0, 40.0, 1.5)
    m.on_scan([0.1, 0.9, float("inf"), 0.5], 0.08, 10.0)
    m.on_plan(plan(0, 5.0))
    m.on_plan(plan(0, 6.0, "blocked"))
    m.on_plan(plan(1, 2.0))
    m.on_event(4.0, "waypoint_reached", {"index": 0, "error": 0.1})
    m.on_event(5.0, "waypoint_reached", {"index": 1, "error": 0.15})
    m.on_event(5.5, "path_blocked", {})
    m.on_event(5.6, "replanned", {})
    m.on_event(5.7, "obstacle_stop", {})
    m.on_event(9.0, "landed", {"result": "success"})
    s = m.summary()
    assert s["success"] and s["mission_time_s"] == 8.0
    assert s["flown_distance_m"] == pytest.approx(1.0)
    assert s["planned_length_m"] == pytest.approx(7.0)
    assert s["plans_total"] == 3 and s["replans"] == 1 and s["blocked_events"] == 1 and s["obstacle_stops"] == 1
    assert s["min_obstacle_distance_m"] == 0.5
    assert s["max_waypoint_error_m"] == 0.15


def test_metrics_empty_summary():
    s = MissionMetrics().summary()
    assert s["mission_time_s"] is None and s["min_obstacle_distance_m"] is None and s["planning_time_ms_mean"] is None


def test_scan_ignored_on_ground():
    m = MissionMetrics()
    m.on_scan([0.3], 0.0, 10.0)
    assert math.isinf(m.min_obstacle_distance)


def test_spawn_command_contains_escaped_sdf():
    cmd = spawn_command(Obstacle("box", 1.0, -2.0, 0.4))
    assert cmd[:4] == ["gz", "service", "-s", "/world/maze/create"]
    req = cmd[-1]
    assert req.startswith('sdf: "') and "<size>0.4 0.4 2.5</size>" in req
    assert "<pose>1.0 -2.0 1.25 0 0 0</pose>" in req


@pytest.mark.parametrize("text,expected", [("start", ("start", None)), ("waypoint:1", ("waypoint", 1)), ("time:12.5", ("time", 12.5))])
def test_parse_trigger(text, expected):
    assert parse_trigger(text) == expected


def test_parse_trigger_rejects_unknown():
    with pytest.raises(ValueError):
        parse_trigger("sometime")


def test_build_obstacles_validates_lengths():
    obs = build_obstacles([1, 2], [3, 4], [0.4, 0.5], ["start", "waypoint:0"])
    assert obs[1].name == "obstacle_1" and obs[1].trigger == "waypoint:0"
    with pytest.raises(ValueError):
        build_obstacles([1], [2, 3], [0.4], ["start"])


def test_trigger_scheduler():
    obs = build_obstacles([0, 1, 2], [0, 1, 2], [0.4] * 3, ["start", "waypoint:0", "time:5"])
    sched = TriggerScheduler(obs, delay=1.0)
    assert [o.name for o in sched.due(0.0)] == ["obstacle_0"]
    assert sched.due(1.0, takeoff_time=0.0) == []
    assert sched.due(2.0, takeoff_time=0.0, reached={0}) == []
    assert [o.name for o in sched.due(3.1, takeoff_time=0.0, reached={0})] == ["obstacle_1"]
    assert [o.name for o in sched.due(5.5, takeoff_time=0.0)] == ["obstacle_2"]
    assert sched.waiting == []


def test_spawn_postponed_near_vehicle():
    obs = build_obstacles([1.0], [0.0], [0.4], ["start"])
    sched = TriggerScheduler(obs)
    assert sched.due(0.0, position=(1.3, 0.0), clearance=0.8) == []
    assert sched.postponed and sched.waiting
    assert [o.name for o in sched.due(1.0, position=(3.0, 0.0), clearance=0.8)] == ["obstacle_0"]
