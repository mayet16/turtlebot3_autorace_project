"""Pure pursuit and speed logic."""
from autorace_lane.control import (ControlParams, LaneController, lookahead_point,
                                   max_path_curvature, pursuit_curvature, to_odom, to_robot)
import numpy as np
import pytest


def straight(y=0.0, length=0.8):
    x = np.arange(0.1, length, 0.02)
    return np.stack([x, np.full_like(x, y)], 1)


def arc(radius, length=0.8):
    s = np.arange(0.0, length, 0.02)
    a = s / radius
    return np.stack([radius * np.sin(a), radius * (1 - np.cos(a))], 1)


def test_lookahead_point_interpolates():
    p = lookahead_point(straight(), 0.3)
    assert p == pytest.approx([0.3, 0.0], abs=1e-6)


def test_pursuit_curvature_on_circle():
    # a point on a circle of radius 0.5 through the robot: pure pursuit gives exactly 1/0.5
    target = arc(0.5)[15]
    assert pursuit_curvature(target) == pytest.approx(2.0, rel=1e-3)
    assert pursuit_curvature(target * [1, -1]) == pytest.approx(-2.0, rel=1e-3)


def test_path_curvature():
    assert max_path_curvature(straight(), 0.45) == pytest.approx(0.0, abs=1e-6)
    assert max_path_curvature(arc(0.25), 0.45) == pytest.approx(4.0, rel=0.1)


def test_circle_curvature_ignores_a_kink():
    # a true arc is measured the same way; a fold (one point 6 mm back along a straight path)
    # is a sharp bend for the Part I measure but not for the 3-point circle
    assert max_path_curvature(arc(0.25), 0.45, circle=0.08) == pytest.approx(4.0, rel=0.05)
    kinked = straight()
    kinked[10, 0] = kinked[9, 0] - 0.006
    assert max_path_curvature(kinked, 0.45) > 10.0
    assert max_path_curvature(kinked, 0.45, circle=0.08) < 1.0


def test_slows_down_before_a_curve():
    p = ControlParams(v_max=0.2, a_lat=0.04, accel=100, w_accel=100)
    fast, slow = LaneController(p), LaneController(p)
    fast.update_path(straight(), 1.0, now=0.0)
    slow.update_path(arc(0.25), 1.0, now=0.0)
    v_fast, _ = fast.command((0, 0, 0), 0.05, 0.05)
    v_slow, w_slow = slow.command((0, 0, 0), 0.05, 0.05)
    assert v_fast == pytest.approx(p.v_max)
    assert v_slow < 0.6 * v_fast and w_slow > 0       # turns left on a left arc


def test_steers_back_to_the_lane():
    c = LaneController(ControlParams(accel=100, w_accel=100))
    c.update_path(straight(y=0.05), 1.0, now=0.0)      # lane centre 5 cm to the left
    _, w = c.command((0, 0, 0), 0.05, 0.05)
    assert w > 0


def test_memory_then_stop():
    p = ControlParams(accel=100, w_accel=100)
    c = LaneController(p)
    c.update_path(straight(), 1.0, now=0.0)
    v_memory, _ = c.command((0, 0, 0), 0.5, 0.05)       # 0.5 s without a new lane
    assert c.state == 'memory' and 0 < v_memory < p.v_max
    v_lost, _ = c.command((0, 0, 0), 2.0, 0.05)
    assert c.state == 'lane lost' and v_lost == 0.0


def test_obstacle_stops():
    c = LaneController(ControlParams(accel=100, w_accel=100))
    c.update_path(straight(), 1.0, now=0.0)
    assert c.command((0, 0, 0), 0.05, 0.05, blocked=True) == (0.0, 0.0)


def test_acceleration_is_limited():
    p = ControlParams(accel=0.4)
    c = LaneController(p)
    c.update_path(straight(), 1.0, now=0.0)
    v, _ = c.command((0, 0, 0), 0.05, 0.05)
    assert v == pytest.approx(0.4 * 0.05)


def test_frames_round_trip():
    pose = (0.3, -0.2, 0.7)
    pts = arc(0.4)
    assert to_robot(to_odom(pts, pose), pose) == pytest.approx(pts)


def test_low_confidence_halves_the_speed():
    p = ControlParams(v_max=0.12, accel=100, w_accel=100)
    c = LaneController(p)
    c.update_path(straight(), 0.0, now=0.0)            # confidence 0: half speed
    v_low, _ = c.command((0, 0, 0), 0.05, 0.05)
    assert v_low == pytest.approx(p.v_max * p.min_confidence_speed)
