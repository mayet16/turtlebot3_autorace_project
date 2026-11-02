"""T08.3: intersection mission (arrow reading, bend fit, turn around the bend centre)."""
import math
from types import SimpleNamespace

from autorace_missions.behaviours import circle_fit, IntersectionMission
from autorace_missions.manager import ManagerParams, World
import numpy as np


def lane(left=(), right=()):
    """Lane-like message: yellow (left) and white (right) points in the robot frame."""
    pts = lambda xy: [SimpleNamespace(x=float(x), y=float(y)) for x, y in xy]   # noqa: E731
    return SimpleNamespace(left=pts(left), right=pts(right))


def straight(y, x0=0.2, x1=0.6):
    return [(x, y) for x in np.arange(x0, x1, 0.02)]


def u_turn(centre, radius, n=25):
    """Return a U of the line ahead (robot frame): the half circle beyond the centre."""
    cx, cy = centre
    angles = np.linspace(-math.pi / 2, math.pi / 2, n)
    return [(cx + radius * math.cos(a), cy + radius * math.sin(a)) for a in angles]


def tip(centre, radius):
    """Return the lane's left line running into a U ahead: near arm, then the U."""
    cx, cy = centre
    return [(x, cy - radius) for x in np.arange(0.2, cx, 0.02)] + u_turn(centre, radius)


def mission(**kw):
    m = IntersectionMission(ManagerParams(**kw))
    w = World(pose=(0.0, 0.0, 0.0))
    m.start(0.0, w)
    return m, w


def read(m, w, arrow, n, t0=0.0, distance=0.8):
    t = t0
    for _ in range(n):
        t += 0.1
        w.signs[arrow] = (t, distance, 0.0)
        command = m.step(t, w)
    return t, command


def test_arrow_is_read_and_locked():
    m, w = mission()
    t, command = read(m, w, 'left', 2)
    assert m.direction is None and command.speed_limit == m.p.intersection_speed
    t, command = read(m, w, 'left', 1, t)
    assert m.direction == 'left'
    read(m, w, 'right', 10, t)                   # the other arrow later: the choice stays
    assert m.direction == 'left'


def test_far_or_tied_arrows_do_not_count():
    m, w = mission()
    t, _ = read(m, w, 'right', 5, distance=2.0)  # too far
    assert m.direction is None
    t, _ = read(m, w, 'right', 2, t)
    t, _ = read(m, w, 'left', 2, t)
    assert m.direction is None                   # 2 : 2, nothing read yet
    read(m, w, 'right', 1, t)
    assert m.direction == 'right'


def test_no_arrow_gives_up():
    m, w = mission(arrow_timeout=5.0)
    assert m.step(4.0, w) is not None
    assert m.step(5.5, w) is None


def test_circle_fit():
    a = np.linspace(0.3, 2.5, 12)
    centre, radius = circle_fit(np.column_stack([0.4 + 0.12 * np.cos(a), 0.3 + 0.12 * np.sin(a)]))
    assert np.allclose(centre, (0.4, 0.3), atol=1e-6) and abs(radius - 0.12) < 1e-6


def test_bend_on_the_inside_only():
    m, w = mission()
    m.direction, m.side = 'left', 1.0
    w.pose = (1.0, 2.0, math.pi / 2)             # odom pose: the fit is stored in odom
    w.lane = lane(left=tip((0.35, 0.25), 0.12))
    m.find_bend(w)
    # robot frame (0.35, 0.25) -> odom: x = 1 - 0.25, y = 2 + 0.35
    assert m.centre is not None and math.dist(m.centre, (0.75, 2.35)) < 0.01
    # a U ahead on the right (the island at the fork) is not the tip of the left branch
    m2, w2 = mission()
    m2.direction, m2.side = 'left', 1.0
    w2.lane = lane(left=tip((0.45, -0.15), 0.12))
    m2.find_bend(w2)
    assert m2.centre is None
    # nor is a separate U further ahead, not joined to the robot's own line
    w2.lane = lane(left=u_turn((0.55, 0.10), 0.12))
    m2.find_bend(w2)
    assert m2.centre is None
    # a wide curve is not a tight bend
    m3, w3 = mission()
    m3.direction, m3.side = 'left', 1.0
    w3.lane = lane(left=u_turn((0.2, 0.4), 0.37, n=40))
    m3.find_bend(w3)
    assert m3.centre is None


def drive(m, w, steps, dt=0.1):
    """Integrate the turn commands (unicycle); return the distances to the bend centre."""
    rho = []
    for _ in range(steps):
        c = m.turn_command(w)
        x, y, yaw = w.pose
        w.pose = (x + c.v * dt * math.cos(yaw), y + c.v * dt * math.sin(yaw), yaw + c.w * dt)
        rho.append(math.dist(w.pose[:2], m.centre))
    return np.array(rho)


def test_turn_follows_the_circle_both_sides():
    for side in (1.0, -1.0):
        m, w = mission()
        m.side = side
        m.centre = (0.0, side * m.p.turn_radius)     # robot on the circle, heading along it
        rho = drive(m, w, 80)
        assert np.abs(rho - m.p.turn_radius).max() < 0.01
        assert side * w.pose[2] > 1.5                # it turned to the correct side


def test_turn_corrects_a_start_off_the_circle():
    m, w = mission()
    m.side = 1.0
    m.centre = (0.05, 0.30)                          # 7 cm too far, the robot 30 deg off
    w.pose = (0.0, 0.0, -0.5)
    rho = drive(m, w, 120)
    assert abs(rho[-20:] - m.p.turn_radius).max() < 0.02


def test_left_branch_sequence():
    """White line to the fork, turn around the yellow tip, follow the yellow line, end."""
    m, w = mission(branch_bends=1, exit_distance=0.2)
    t, _ = read(m, w, 'left', 3)
    w.lane = lane(left=tip((0.35, 0.25), 0.12), right=straight(-0.11))
    command = m.step(t + 0.1, w)
    assert command.mode == 'follow' and command.line == 'white' and m.centre is not None
    w.pose = (0.35, 0.0, 0.0)                        # tip centre abeam on the left
    command = m.step(t + 0.2, w)
    assert command.mode == 'external' and command.w > 0 and m.turning
    w.pose = (0.5, 0.1, 1.2)                         # turned 1.2 rad, yellow line alongside
    w.lane = lane(left=straight(0.11))
    command = m.step(t + 0.3, w)
    assert m.turns == 1 and command.mode == 'follow' and command.line == 'yellow'
    assert not m.preemptible()                       # next bend not seen yet
    m.centre = (0.9, 0.6)
    assert m.preemptible()
    m.centre = None
    w.pose = (0.5, 0.35, 1.2)                        # 0.25 m further
    assert m.step(t + 0.4, w) is None                # done: normal lane following


def test_bend_into_the_junction_before_the_arrow():
    for arrow in ('left', 'right'):
        m, w = mission()
        w.lane = lane(left=tip((0.35, 0.25), 0.12), right=straight(-0.11))
        command = m.step(0.1, w)
        assert command.mode == 'follow' and m.centre is not None and m.direction is None
        w.pose = (0.35, 0.0, 0.0)                    # tip centre abeam, arrow not read yet
        command = m.step(0.2, w)
        assert command.mode == 'external' and command.w > 0        # the bend starts
        w.pose = (0.5, 0.05, 0.8)                    # 0.8 rad into the bend, arrow in view
        w.lane = lane(right=straight(-0.11))
        t, command = read(m, w, arrow, 3, 0.2)
        if arrow == 'left':
            assert m.turning and command.mode == 'external' and command.w > 0
        else:
            assert not m.turning and command.mode == 'follow' and command.line == 'white'
    m, w = mission()                                 # no arrow at all: stop after the bend
    w.lane = lane(left=tip((0.35, 0.25), 0.12))
    m.step(0.1, w)
    w.pose = (0.35, 0.0, 0.0)
    m.step(0.2, w)
    w.pose = (0.6, 0.2, 1.6)
    assert m.step(0.3, w).mode == 'stop'


def test_line_lost_at_a_fitted_bend_starts_the_turn():
    m, w = mission()
    t, _ = read(m, w, 'right', 3)
    m.centre = (0.30, -0.25)                         # a fitted bend ahead on the right
    m.line_seen = t
    w.lane = lane()                                  # the white line went out of view
    command = m.step(t + 0.5, w)                     # centre still ahead: straight on
    assert not m.turning and command.mode == 'external' and command.w == 0.0
    w.pose = (0.30, 0.0, 0.0)                        # centre abeam on the right: turn
    command = m.step(t + 0.6, w)
    assert m.turning and command.mode == 'external' and command.w < 0
