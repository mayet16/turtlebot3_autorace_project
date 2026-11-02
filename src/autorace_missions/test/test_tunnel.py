"""T08.7: tunnel (occupancy grid, A* path in the room, pure pursuit point)."""
import math

from autorace_missions.tunnel import GridPlanner, pursuit_point, scan_points_robot, to_odom
import numpy as np


def circle(c, r=0.1, n=40):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.stack([c[0] + r * np.cos(a), c[1] + r * np.sin(a)], 1)


def room():
    """2 x 2 m room: entrance at (0, 0) in the bottom wall, exit in the left wall at y 1.7."""
    g = GridPlanner((-0.8, 0.9))
    wall = lambda a, b: np.linspace(a, b, 200)                  # noqa: E731
    bottom = [(x, 0.0) for x in np.linspace(-1.8, 0.2, 200) if not -0.17 < x < 0.17]
    right = np.stack([np.full(200, 0.2), wall(0.0, 2.0)], 1)
    top = np.stack([wall(-1.8, 0.2), np.full(200, 2.0)], 1)
    left = [(-1.8, y) for y in np.linspace(0.0, 2.0, 200) if not 1.53 < y < 1.87]
    for _ in range(2):
        for pts in (np.array(bottom), right, top, np.array(left), circle((-0.45, 0.6))):
            g.add(pts)
    return g


def test_path_through_the_room_keeps_clear():
    g = room()
    g.allowed = np.ones_like(g.allowed)
    path = g.plan((0.0, 0.2), (-2.1, 1.7))
    assert path is not None
    pts = np.array(path)
    assert np.linalg.norm(pts[-1] - (-2.1, 1.7)) < 0.05
    # clear of the obstacle by more than the inflation, and through the exit opening
    assert np.min(np.linalg.norm(pts - (-0.45, 0.6), axis=1)) > 0.1 + g.inflate
    crossing = pts[np.argmin(np.abs(pts[:, 0] + 1.8))]
    assert 1.53 + g.inflate - 0.02 < crossing[1] < 1.87 - g.inflate + 0.02


def test_blocked_goal_takes_the_nearest_free_cell():
    g = room()
    path = g.plan((0.0, 0.2), (-1.8, 1.53))       # on the end of the wall
    assert path is not None and np.linalg.norm(np.array(path[-1]) - (-1.8, 1.53)) < 0.3


def test_path_stays_in_the_allowed_cells():
    g = GridPlanner((0.0, 0.0), size=2.0)
    g.add(np.array([(0.0, y) for y in np.linspace(-0.3, 0.6, 60)] * 2))   # a wall in the way
    x, y = g.centres()
    g.allowed = y > -0.2                          # not around its lower end
    path = g.plan((-0.4, 0.0), (0.4, 0.0))
    assert path is not None and max(p[1] for p in path) > 0.6       # around the upper end
    g.allowed = (y > -0.2) & (y < 0.5)
    assert g.plan((-0.4, 0.0), (0.4, 0.0)) is None


def test_pursuit_point_and_frames():
    path = [np.array([x, 0.0]) for x in np.arange(0.0, 1.0, 0.03)]
    p = pursuit_point(path, np.array([0.3, 0.05]), 0.2)
    assert abs(p[0] - 0.5) < 0.04 and p[1] == 0.0
    pts = scan_points_robot([1.0, np.inf, 0.5], 0.0, math.pi / 2, lidar_x=0.0)
    assert np.allclose(pts, [[1.0, 0.0], [-0.5, 0.0]], atol=1e-9)
    odom = to_odom(pts, (1.0, 2.0, math.pi / 2))
    assert np.allclose(odom, [[1.0, 3.0], [1.0, 1.5]], atol=1e-9)


def test_tunnel_mission_gives_up_without_an_entrance():
    from types import SimpleNamespace
    from autorace_missions.behaviours import TunnelMission
    from autorace_missions.manager import ManagerParams, World
    m = TunnelMission(ManagerParams())
    w = World(pose=(0.0, 0.0, 0.0))
    w.scan = SimpleNamespace(ranges=np.full(360, np.inf), angle_min=0.0,
                             angle_increment=2 * math.pi / 360)
    w.lane = SimpleNamespace(left=[SimpleNamespace(x=0.2, y=0.1)] * 20, right=[])
    m.start(0.0, w)
    assert m.step(0.1, w).mode == 'follow'       # lines: follow the lane
    w.lane = SimpleNamespace(left=[], right=[])   # lines ended, no walls anywhere
    x, command = 0.0, None
    for k in range(30):
        x += 0.05
        w.pose = (x, 0.0, 0.0)
        command = m.step(0.2 + 0.5 * k, w)
        if command is None:
            break
    assert command is None and 1.0 <= x <= 1.2


def test_opening_ahead_trigger():
    from types import SimpleNamespace
    from autorace_missions.manager import ManagerParams, MissionManager, World

    def scan(points):
        ranges = np.full(360, np.inf)
        for x, y in points:
            k = int(round(math.degrees(math.atan2(y, x)))) % 360
            ranges[k] = math.hypot(x, y)
        return SimpleNamespace(ranges=ranges, angle_min=0.0, angle_increment=math.radians(1))

    m = MissionManager(ManagerParams(missions='tunnel'))
    w = World(pose=(0.0, 0.0, 0.0))
    w.scan = scan([(0.4, 0.17), (0.4, -0.17)])          # an opening of 0.34 m ahead
    assert m.opening_ahead(w) and m.triggered(0.0, w) == 'tunnel'
    w.scan = scan([(0.4, 0.17)])                        # a wall on one side only
    assert not m.opening_ahead(w)
    w.scan = scan([(0.4, 0.06), (0.4, -0.06)])          # too narrow
    assert not m.opening_ahead(w)
