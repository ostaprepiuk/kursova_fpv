import math

from uav_mission.mission.safety import SafetyMonitor, SafetyConfig
from uav_mission.mission.state import MissionState
from uav_mission.core.scan_layer import ScanObstacleLayer


def monitor():
    m = SafetyMonitor(SafetyConfig(data_timeout=1.0, stop_distance=0.5, critical_distance=0.25))
    for name in ("odom", "scan", "map"):
        m.touch(name, 10.0)
    return m


def test_fresh_data_is_ok(make_scan):
    v = monitor().evaluate(10.5, ["odom", "scan", "map"], make_scan([5.0] * 360), (0.0, 0.0))
    assert v.ok


def test_stale_data_triggers_failsafe():
    v = monitor().evaluate(12.0, ["odom", "scan"])
    assert not v.ok and v.action == "failsafe" and "odom" in v.reason


def test_never_seen_topic_is_stale():
    v = monitor().evaluate(10.0, ["tf"])
    assert v.action == "failsafe"


def test_obstacle_ahead_stops(make_scan):
    ranges = [5.0] * 360
    ranges[180] = 0.4
    v = monitor().evaluate(10.0, ["odom"], make_scan(ranges), (0.5, 0.0), yaw=0.0)
    assert not v.ok and v.action == "stop" and v.reason.startswith("obstacle_ahead")


def test_obstacle_behind_is_ignored(make_scan):
    ranges = [5.0] * 360
    ranges[0] = 0.3
    v = monitor().evaluate(10.0, ["odom"], make_scan(ranges), (0.5, 0.0), yaw=0.0)
    assert v.ok


def test_critical_distance_reported(make_scan):
    ranges = [5.0] * 360
    ranges[180] = 0.2
    v = monitor().evaluate(10.0, ["odom"], make_scan(ranges), (0.5, 0.0), yaw=0.0)
    assert v.reason.startswith("critical")


def test_invalid_ranges_filtered(make_scan):
    m = monitor()
    scan = make_scan([float("inf"), float("nan"), 0.01, 3.0])
    assert m.min_range(scan) == 3.0
    assert math.isinf(m.min_range(make_scan([float("inf")] * 4)))


def test_hovering_skips_direction_check(make_scan):
    ranges = [0.3] * 360
    assert monitor().evaluate(10.0, ["odom"], make_scan(ranges), (0.0, 0.0)).ok


def test_airborne_states():
    assert MissionState.FOLLOW.airborne
    assert not MissionState.WAIT_READY.airborne


def test_scan_layer_projects_and_forgets():
    layer = ScanObstacleLayer(memory_seconds=1.0, resolution=0.1)
    layer.add_scan(0.0, 1.0, 2.0, 0.0, 0.0, math.pi / 2, [1.0, float("inf"), 0.05, 7.0])
    pts = layer.points()
    assert len(pts) == 1
    assert pts[0][0] == 2.0 and abs(pts[0][1] - 2.0) < 1e-9
    layer.add_scan(5.0, 0.0, 0.0, 0.0, 0.0, 1.0, [])
    assert layer.points() == []
