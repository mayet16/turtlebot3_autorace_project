"""T08.4: barrier faces from a lidar scan, the barrier map and the path through the gaps."""
import math
from types import SimpleNamespace

from autorace_missions.behaviours import ConstructionMission
from autorace_missions.construction import BarrierMap, BarrierParams, faces
from autorace_missions.manager import ManagerParams, MissionManager, World
import numpy as np

# the AutoRace zone in a road frame: the robot drives along +x, left = +y;
# barriers 0.25 x 0.10 m, alternately closing the left and the right half of a 0.49 m road
BARRIERS = [(0.60, 0.11), (1.06, -0.13), (1.52, 0.11)]      # (front face x, centre y)


def box_edges(x, y, length=0.25, depth=0.10):
    a, b = (x, y - length / 2), (x, y + length / 2)
    c, d = (x + depth, y + length / 2), (x + depth, y - length / 2)
    return [(a, b), (b, c), (c, d), (d, a)]


def ray_cast(pose, barriers, n=360, max_range=3.5):
    """Return a LaserScan-like object for a robot at pose (lidar at the robot centre)."""
    x, y, yaw = pose
    edges = [e for bx, by in barriers for e in box_edges(bx, by)]
    ranges = []
    for k in range(n):
        a = yaw + 2 * math.pi * k / n
        d = np.array([math.cos(a), math.sin(a)])
        best = math.inf
        for (p1, p2) in edges:
            p1, p2 = np.array(p1), np.array(p2)
            m = np.array([d, p1 - p2]).T
            if abs(np.linalg.det(m)) < 1e-9:
                continue
            t, u = np.linalg.solve(m, p1 - np.array([x, y]))
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        ranges.append(best if best < max_range else math.inf)
    return SimpleNamespace(ranges=ranges, angle_min=0.0, angle_increment=2 * math.pi / n)


def params():
    return BarrierParams(lidar_x=0.0)


def test_faces_of_a_scan():
    scan = ray_cast((0.2, 0.0, 0.0), BARRIERS)
    p = params()
    from autorace_missions.construction import scan_points
    found = faces(scan_points(scan.ranges, 0.0, scan.angle_increment, (0.2, 0.0, 0.0), p), p)
    centres = sorted(round(float((a[0] + b[0]) / 2), 2) for a, b in found)
    assert centres[:2] == [0.6, 1.06]                # front faces of the first two barriers


def test_path_through_the_gaps():
    m = BarrierMap(params())
    for x in (0.2, 0.5, 0.9):                        # the third barrier appears later
        scan = ray_cast((x, 0.0, 0.0), BARRIERS)
        m.add_scan(scan.ranges, scan.angle_min, scan.angle_increment, (x, 0.0, 0.0))
    assert len(m.barriers) == 3
    road, left = m.road()
    assert road[0] > 0.99
    wps = m.waypoints((0.9, 0.0, 0.0))
    lateral = [round(float(w[1]), 2) for w in wps]
    # barrier 1 closes the left half: pass right of its end (y -0.015) by 0.13, and so on
    assert lateral[0] == lateral[1] < -0.08 and lateral[2] == lateral[3] > 0.08
    assert lateral[4] == lateral[5] < -0.08
    xs = [float(w[0]) for w in wps]
    assert xs == sorted(xs) and xs[0] < 0.6 and xs[1] > 0.7    # before and behind barrier 1


def test_road_direction_does_not_depend_on_the_start_heading():
    m = BarrierMap(params())
    pose = (0.1, 0.05, 1.4)                          # still turning into the zone
    scan = ray_cast(pose, BARRIERS)
    m.add_scan(scan.ranges, scan.angle_min, scan.angle_increment, pose)
    road, _ = m.road()
    assert m.barriers and road[0] > 0.95             # along +x, towards the barriers


def test_lidar_trigger_needs_two_parallel_faces():
    mm = MissionManager(ManagerParams(missions='construction'))
    w = World(pose=(0.1, 0.0, 0.0), scan=ray_cast((0.1, 0.0, 0.0), BARRIERS))
    ahead = mm.barriers_ahead(w)
    assert len(ahead) >= 2 and min(ahead) < 0.6
    w.scan = ray_cast((0.1, 0.0, 0.0), BARRIERS[:1])   # one box alone: not the zone
    assert mm.barriers_ahead(w) == []


def test_mission_drives_through_the_gaps():
    """Closed loop on the simulated scan: unicycle, no contact with the barriers."""
    m = ConstructionMission(ManagerParams(construction_near=0.6))
    m.p.lidar_x = 0.0
    w = World(pose=(0.0, 0.0, 0.0))
    m.start(0.0, w)
    m.map.p.lidar_x = 0.0
    edges = [e for bx, by in BARRIERS for e in box_edges(bx, by)]
    t, dt, closest = 0.0, 0.1, math.inf
    for _ in range(1500):
        w.scan = ray_cast(w.pose, BARRIERS)
        c = m.step(t, w)
        if c is None:
            break
        v, om = (c.v, c.w) if c.mode == 'external' else (c.speed_limit or 0.05, 0.0)
        x, y, yaw = w.pose
        w.pose = (x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw), yaw + om * dt)
        if m.planning and m.map.p.lidar_x != 0.0:
            m.map.p.lidar_x = 0.0
        for (p1, p2) in edges:                       # distance robot centre -> barrier edges
            p1, p2, q = np.array(p1), np.array(p2), np.array(w.pose[:2])
            u = np.clip((q - p1) @ (p2 - p1) / ((p2 - p1) @ (p2 - p1)), 0, 1)
            closest = min(closest, np.linalg.norm(q - (p1 + u * (p2 - p1))))
        t += dt
    assert c is None and w.pose[0] > 1.5             # done, behind the last barrier
    assert closest > 0.089 + 0.01                    # half the robot width + 1 cm (the
    # narrowest gap, 0.23 m, leaves 2.6 cm a side when exactly centred)
