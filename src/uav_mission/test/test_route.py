import pytest

from uav_mission.core.geometry import Point, polyline_length, count_turns, turn_angle
from uav_mission.mission.route import Route, WaypointTracker


def test_targets_follow_minus_offset_formula():
    wps = Route([(5.2, 0.2), (7.8, -0.1), (8.2, 0.8), (5.8, 1.4)]).resolve(Point(7.0, -1.85))
    assert wps[0].target.x == pytest.approx(1.8)
    assert wps[0].target.y == pytest.approx(-2.05)
    assert wps[1].target.y == pytest.approx(-1.75)


def test_route_requires_four_points():
    with pytest.raises(ValueError):
        Route([(1, 1), (2, 2), (3, 3)])


def test_route_from_flat_list():
    r = Route.from_flat([1, 2, 3, 4, 5, 6, 7, 8])
    assert r.offsets[2] == (5.0, 6.0)
    with pytest.raises(ValueError):
        Route.from_flat([1, 2, 3])


def test_tracker_reach_and_confirm():
    wps = Route([(1, 0), (2, 0), (3, 0), (4, 0)]).resolve(Point(0, 0))
    t = WaypointTracker(wps, 0.2)
    assert not t.reached(Point(0, 0))
    assert t.reached(Point(-0.9, 0.1))
    err = t.confirm(Point(-0.9, 0.1))
    assert err == pytest.approx(0.1414, abs=1e-3)
    assert t.current.index == 1
    for _ in range(3):
        t.confirm(Point(0, 0))
    assert t.finished and t.current is None
    assert not t.reached(Point(0, 0))


def test_geometry_helpers():
    pts = [Point(0, 0), Point(1, 0), Point(1, 1), Point(2, 1)]
    assert polyline_length(pts) == pytest.approx(3)
    assert count_turns(pts) == 2
    assert turn_angle(Point(0, 0), Point(1, 0), Point(2, 0)) == pytest.approx(0)
