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


def test_speed_limit_and_min_speed():
    p = ControlParams(v_max=0.12, accel=100, w_accel=100)
    c = LaneController(p)
    c.update_path(straight(), 0.0, now=0.0)            # confidence 0: half speed normally
    v_low, _ = c.command((0, 0, 0), 0.05, 0.05)
    assert v_low == pytest.approx(p.v_max * p.min_confidence_speed)
    v_floor, _ = c.command((0, 0, 0), 0.05, 0.05, min_speed=0.12)
    assert v_floor == pytest.approx(0.12)              # a mission must cross in time
    v_limit, _ = c.command((0, 0, 0), 0.05, 0.05, speed_limit=0.05)
    assert v_limit == pytest.approx(0.05 * p.min_confidence_speed)
    curve = LaneController(p)
    curve.update_path(arc(0.25), 1.0, now=0.0)
    v_curve, _ = curve.command((0, 0, 0), 0.05, 0.05, min_speed=0.2)
    assert v_curve <= 0.11                             # the curve limit still applies


def test_one_line_centre_from_either_end():
    from autorace_lane.control import one_line_centre, robot_side
    yellow = straight(0.11)
    assert robot_side(yellow) == -1 and robot_side(yellow[::-1]) == 1
    for line in (yellow, yellow[::-1]):          # walked from either end: same centre
        centre = one_line_centre(line, True, 0.22)
        assert np.allclose(centre[:, 1], 0.0, atol=1e-6) and centre[-1, 0] > centre[0, 0]
    white = straight(-0.11)
    assert np.allclose(one_line_centre(white[::-1], False, 0.22)[:, 1], 0.0, atol=1e-6)
    # a curve crossing in front of the robot (the yellow outer line of a right turn)
    a = np.linspace(2.0, 0.6, 30)
    curve = np.stack([0.15 + 0.37 * np.sin(a), -0.37 + 0.37 * np.cos(a) + 0.37], 1)
    for line in (curve, curve[::-1]):
        centre = one_line_centre(line, True, 0.22)
        r = np.linalg.norm(centre - (0.15, 0.0), axis=1)
        assert np.allclose(r, 0.37 - 0.11, atol=0.01)   # inside the curve, towards the robot
