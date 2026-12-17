import math

import pytest

from uav_mission.core.geometry import Point
from uav_mission.mission.follower import PathFollower, FollowerConfig, approach_speed, VelocityCommand


def follower(**kw):
    f = PathFollower(FollowerConfig(**kw))
    f.set_path([Point(0, 0), Point(4, 0), Point(4, 4)])
    return f


def test_speed_never_exceeds_limit():
    f = follower(max_speed=0.5)
    for x in [0.0, 1.0, 2.0, 3.0]:
        cmd = f.command(Point(x, 0), Point(4, 4))
        assert cmd.speed <= 0.5 + 1e-9


def test_slows_down_near_goal():
    cfg = FollowerConfig(max_speed=0.5, approach_gain=0.6, min_speed=0.05)
    assert approach_speed(5.0, cfg) == 0.5
    assert approach_speed(0.2, cfg) == pytest.approx(0.12)
    assert approach_speed(0.0, cfg) == 0.05


def test_switches_segment_at_corner():
    f = follower(corner_radius=0.3)
    f.command(Point(3.8, 0.0), Point(4, 4))
    cmd = f.command(Point(3.9, 0.1), Point(4, 4))
    assert f.segment == 2
    assert cmd.vy > 0 and abs(cmd.vx) < cmd.vy


def test_slows_before_sharp_turn():
    f = follower(max_speed=0.5, corner_slowdown=0.6, lookahead=0.6)
    far = f.command(Point(1.0, 0.0), Point(4, 4)).speed
    f2 = follower(max_speed=0.5, corner_slowdown=0.6, lookahead=0.6)
    near = f2.command(Point(3.2, 0.0), Point(4, 4)).speed
    assert near < far


def test_heads_towards_current_target():
    cmd = follower().command(Point(1.0, 0.5), Point(4, 4))
    assert cmd.vx > 0
    assert math.atan2(cmd.vy, cmd.vx) < 0


def test_no_path_gives_zero_command():
    f = PathFollower(FollowerConfig())
    assert f.command(Point(0, 0), Point(1, 1)) == VelocityCommand.zero()
    assert not f.has_path


def test_remaining_points_after_progress():
    f = follower(corner_radius=0.3)
    f.command(Point(3.9, 0.0), Point(4, 4))
    assert f.remaining_points()[0] == Point(4, 0)


def test_at_target_zero_command():
    f = PathFollower(FollowerConfig())
    f.set_path([Point(0, 0), Point(1, 0)])
    assert f.command(Point(1, 0), Point(1, 0)).speed == 0.0
