"""T08.5: parking mission (aisle seen by the camera, parked robot by the lidar, the slot)."""
import math
from types import SimpleNamespace

from autorace_missions.behaviours import ParkingMission
from autorace_missions.manager import ManagerParams, World
import numpy as np


def lane(left=()):
    """Lane-like message with yellow points (robot frame)."""
    return SimpleNamespace(left=[SimpleNamespace(x=float(x), y=float(y)) for x, y in left],
                           right=[])


def line(y, angle=0.0):
    """Yellow line points ahead of the robot, through (0, y), at angle to the heading."""
    return [(x, y + x * math.tan(angle)) for x in np.arange(0.1, 0.42, 0.02)]


def scan_of_circle(pose, centre, radius=0.05, lidar_x=-0.032):
    """360-ray scan (inf where nothing) of one round object, odom centre."""
    x, y, yaw = pose
    lx, ly = x + lidar_x * math.cos(yaw), y + lidar_x * math.sin(yaw)
    angles = np.arange(360) * 2 * math.pi / 360
    ranges = np.full(360, np.inf)
    cx, cy = centre[0] - lx, centre[1] - ly
    for i, a in enumerate(angles):
        dx, dy = math.cos(yaw + a), math.sin(yaw + a)
        b = dx * cx + dy * cy
        c = cx * cx + cy * cy - radius * radius
        if b > 0 and b * b - c >= 0:
            ranges[i] = b - math.sqrt(b * b - c)
    return SimpleNamespace(ranges=ranges, angle_min=0.0, angle_increment=2 * math.pi / 360)


def mission_in_aisle(pose=(0.0, 0.0, 0.0)):
    """Return a mission that has just turned into an aisle along +x (road along -y)."""
    m = ParkingMission(ManagerParams())
    w = World(pose=pose)
    m.start(0.0, w)
    m.road = -math.pi / 2                      # aisle = road + 90 deg = +x
    # entry corner on the left of the aisle centre line (y = 0), turn_radius from it
    m.centre_in = (-0.3, m.p.turn_radius)
    m.stage = 'aisle'
    return m, w


def test_aisle_seen_from_either_line():
    m, w = mission_in_aisle()
    half = m.p.parking_aisle_half
    w.lane = lane(line(half + 0.02))           # left line, robot 2 cm right of the centre
    angle, offset = m.aisle_view(w)
    assert abs(angle) < 1e-6 and abs(offset - 0.02) < 1e-6
    w.lane = lane(line(-half + 0.02))          # right line: the same offset
    assert abs(m.aisle_view(w)[1] - 0.02) < 1e-6
    w.lane = lane(line(half, 0.2))             # robot turned 0.2 rad: angle -> heading error
    assert abs(m.aisle_view(w)[0] - 0.2) < 1e-3
    w.lane = lane(line(half, 1.0))             # across the robot: not an aisle line
    assert m.aisle_view(w) is None


def test_aisle_centre_line_corrected():
    m, w = mission_in_aisle()
    w.lane = lane(line(m.p.parking_aisle_half - 0.03))   # the true centre is 3 cm right
    for _ in range(5):
        m.measure_aisle(w)
    point, d, _ = m.aisle_frame()
    assert abs(point[1] - (-0.03)) < 1e-6 and np.allclose(d, (1.0, 0.0), atol=1e-9)


def test_parked_robot_side_and_slot():
    for side in (1.0, -1.0):                   # parked on the left / on the right
        m, w = mission_in_aisle()
        parked = (0.5, side * m.p.parking_slot_offset)
        for x in np.arange(0.0, 0.6, 0.02):
            w.pose = (x, 0.0, 0.0)
            w.scan = scan_of_circle(w.pose, parked)
            command = m.step(x * 10, w)
            if m.stage != 'aisle':
                break
        assert m.stage == 'turn to the slot'
        assert abs(w.pose[0] - parked[0]) < 0.06  # stopped with the parked robot abeam
        assert m.free == -side                 # the free slot is the other one
        assert command.mode == 'external' and command.v == 0.0 and command.w * m.free > 0
        expected = m.p.parking_slot_offset + m.p.parking_body_offset
        assert abs(m.depth - expected) < 0.01


def test_park_wait_and_reverse():
    m, w = mission_in_aisle()
    m.free, m.depth = 1.0, 0.25
    m.next_stage(0.0, 'parked')
    w.pose = (0.5, 0.25, math.pi / 2)
    assert m.step(1.0, w).mode == 'stop'
    command = m.step(m.p.parking_wait + 0.1, w)
    assert m.stage == 'out of the slot' and command.v < 0


def test_stop_at_the_slots_and_look_when_not_seen_driving():
    m, w = mission_in_aisle()
    parked = (0.47, -m.p.parking_slot_offset)    # on the right; slots 0.77 m from the corner
    t = 0.0
    for x in np.arange(0.0, 0.6, 0.02):          # driving: the beam misses it
        t += 0.25
        w.pose, w.scan = (x, 0.0, 0.0), None
        command = m.step(t, w)
        if m.stage != 'aisle':
            break
    assert m.stage == 'look' and command.mode == 'stop'
    assert abs(w.pose[0] - (-0.3 + m.p.parking_slot_along)) < 0.03
    w.scan = scan_of_circle(w.pose, parked)      # standing still: seen
    m.step(t + 0.1, w)
    command = m.step(t + 0.2, w)
    assert m.stage == 'turn to the slot' and m.free == 1.0 and command.w > 0
    m2, w2 = mission_in_aisle()                  # no parked robot at all: the left slot
    m2.next_stage(0.0, 'look')
    m2.step(0.5, w2)
    m2.step(m2.p.parking_look + 0.1, w2)
    assert m2.stage == 'turn to the slot' and m2.free == 1.0
