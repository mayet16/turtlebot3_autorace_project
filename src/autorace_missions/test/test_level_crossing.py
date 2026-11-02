"""T08.6: level crossing bar detection and mission (stop while down, pass after it went up)."""
from autorace_missions.behaviours import LevelCrossingMission
from autorace_missions.level_crossing import BAR_THICKNESS, detect_bar
from autorace_missions.manager import ManagerParams, World
import cv2
import numpy as np

K = np.array([[190.0, 0, 200], [0, 190.0, 150], [0, 0, 1]])


def scene():
    image = np.full((300, 400, 3), 215, np.uint8)        # grey sky
    image[160:] = 20                                      # black floor
    return image


def draw_bar(image, x, y, length, thickness, vertical=False, stripes=7):
    """Red and white stripes, horizontal (down) or vertical (up)."""
    step = length / stripes
    for i in range(stripes):
        colour = (0, 0, 210) if i % 2 == 0 else (235, 235, 235)
        if vertical:
            cv2.rectangle(image, (x, int(y + i * step)), (x + thickness - 1,
                          int(y + (i + 1) * step) - 1), colour, -1)
        else:
            cv2.rectangle(image, (int(x + i * step), y), (int(x + (i + 1) * step) - 1,
                          y + thickness - 1), colour, -1)
    return image


def test_bar_down_and_distance():
    bar = detect_bar(draw_bar(scene(), 150, 120, 100, 19), K)
    assert bar is not None and bar.state == 'down' and bar.stripes == 4
    assert bar.box[2] >= 98                                # red stripes at both ends
    assert abs(bar.distance - 190 * BAR_THICKNESS / 19) < 1e-6
    assert abs(bar.bearing) < 0.02                         # centred


def test_bar_up_beside_the_road():
    bar = detect_bar(draw_bar(scene(), 300, 40, 110, 12, vertical=True), K)
    assert bar is not None and bar.state == 'up' and bar.bearing < 0   # to the right
    cut = detect_bar(draw_bar(scene(), 300, -20, 110, 12, vertical=True), K)
    assert cut.state == 'up' and cut.distance == 0.0       # top out of the image: unknown


def test_single_red_blobs_are_not_a_bar():
    image = scene()
    octagon = cv2.ellipse2Poly((100, 100), (30, 30), 0, 0, 360, 45)
    cv2.fillPoly(image, [octagon], (0, 0, 210))            # STOP plate
    cv2.putText(image, 'STOP', (78, 106), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
    cv2.circle(image, (250, 100), 25, (0, 0, 210), -1)     # no-entry plate
    cv2.rectangle(image, (237, 96), (263, 104), (255, 255, 255), -1)
    cv2.ellipse(image, (330, 100), (9, 6), 0, 0, 360, (0, 0, 230), -1)   # red lamp
    assert detect_bar(image, K) is None


def mission():
    m = LevelCrossingMission(ManagerParams())
    w = World(pose=(0.0, 0.0, 0.0))
    m.start(0.0, w)
    return m, w


def run(m, w, t0, t1, state=None, distance=None, x=None, dt=0.1):
    """Step from t0 to t1 with the bar seen in state at distance (None: not seen)."""
    t, command = t0, None
    while t < t1:
        t += dt
        if state is not None:
            w.signs['bar_' + state] = (t, distance, 0.0)
        if x is not None:
            w.pose = (x(t), 0.0, 0.0)
        command = m.step(t, w)
    return t, command


def test_wait_while_down_then_pass():
    m, w = mission()
    t, command = run(m, w, 0.0, 1.0, 'down', 0.5)
    assert command.mode == 'follow' and command.speed_limit == m.p.level_speed
    t, command = run(m, w, t, 2.0, 'down', 0.18)
    assert command.mode == 'stop' and m.stage == 'wait'
    t, command = run(m, w, t, 3.5)                          # not seen for 1.5 s: not yet
    assert command.mode == 'stop'
    t, command = run(m, w, t, 3.6, 'up', 0.0)               # the raised pole: it went up
    assert m.stage == 'pass' and command.min_speed == m.p.level_pass_speed
    w.signs.pop('bar_up')
    t, command = run(m, w, t, 10.0, x=lambda t: 0.12 * (t - 3.6))
    assert command is None                                  # passed
    m, w = mission()                                        # not seen down for long: up
    t, command = run(m, w, 0.0, 1.0, 'down', 0.18)
    t, command = run(m, w, t, 4.2)
    assert m.stage == 'pass'


def test_bar_up_on_arrival_waits_for_a_whole_cycle():
    m, w = mission()
    t, command = run(m, w, 0.0, 1.0, 'up', 0.45)            # up already: time left unknown
    assert command.mode == 'stop' and m.stage == 'wait'
    t, command = run(m, w, t, 6.0, 'down', 0.3)             # it goes down ...
    assert command.mode == 'stop'
    w.signs.pop('bar_down')
    t, command = run(m, w, t, 6.5, 'up', 0.45)              # ... and up again: pass
    assert m.stage == 'pass'


def test_no_bar_ends_the_mission():
    m, w = mission()
    t, command = run(m, w, 0.0, 30.0, x=lambda t: 0.08 * t)
    assert command is None


def test_bar_going_up_far_away_is_not_trusted():
    m, w = mission()
    t, command = run(m, w, 0.0, 1.0, 'down', 0.9)          # seen down from 0.9 m ...
    w.signs.pop('bar_down')
    t, command = run(m, w, t, 3.0)                          # ... then up: too far to pass
    assert m.stage == 'approach' and command.speed_limit == m.p.level_speed
    t, command = run(m, w, t, 4.0, 'up', 0.45)              # wait at the pole for a cycle
    assert m.stage == 'wait' and command.mode == 'stop'


def test_level_crossing_once_per_lap():
    from autorace_missions.manager import MissionManager
    mm = MissionManager(ManagerParams(missions='level_crossing'))
    w = World(pose=(0.0, 0.0, 0.0))
    mm.finished['level_crossing'] = 0.0
    for t in (30.0, 30.1, 30.2):                 # the stop sign again after the cooldown
        mm.add_sign(t, 'stop', 0.4)
    assert mm.triggered(30.2, w) is None
    for t in (160.0, 160.1, 160.2):              # a lap later
        mm.add_sign(t, 'stop', 0.4)
    assert mm.triggered(160.2, w) == 'level_crossing'


def test_raised_pole_seen_close_with_square_stripes():
    image = scene()
    # two red stripes of 33 x 27 px with a grey one between (the pole from the waiting place)
    for y in (19, 72):
        cv2.rectangle(image, (290, y), (322, y + 26), (0, 0, 200), -1)
    cv2.rectangle(image, (290, 46), (322, 71), (150, 150, 150), -1)
    bar = detect_bar(image, K)
    assert bar is not None and bar.state == 'up'


def test_stops_at_the_remembered_bar_when_it_is_not_seen():
    m, w = mission()
    cam = m.p.level_camera_x
    bar_x = 1.0                                             # the bar line (odom x)
    t, command = run(m, w, 0.0, 0.5, 'down', bar_x - cam)   # seen down from 1 m, at x 0
    w.signs.pop('bar_down')
    t, command = run(m, w, t, 1.0, 'up', 0.9)               # then up, far: time left unknown
    w.signs.pop('bar_up')
    x = lambda t: 0.06 * (t - 1.0)                          # noqa: E731
    while m.stage == 'approach' and t < 30:                 # bar not seen any more
        t, command = run(m, w, t, t + 0.1, x=x)
    assert m.stage == 'wait' and command.mode == 'stop'
    gap = bar_x - (w.pose[0] + cam)
    assert abs(gap - m.p.level_wait_distance) < 0.02


def test_bar_on_another_road_does_not_trigger():
    from autorace_missions.manager import MissionManager
    mm = MissionManager(ManagerParams(missions='level_crossing'))
    w = World(pose=(0.0, 0.0, 0.0))
    for t in (10.0, 10.1, 10.2):                 # down, 0.5 m away, 34 deg to the left
        mm.add_sign(t, 'bar_down', 0.5, 0.6)
    assert mm.triggered(10.2, w) is None
    for t in (20.0, 20.1, 20.2):                 # straight ahead
        mm.add_sign(t, 'bar_down', 0.5, 0.1)
    assert mm.triggered(20.2, w) == 'level_crossing'
