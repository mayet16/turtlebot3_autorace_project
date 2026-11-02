"""T08.1: mission switch, sign confirmation and the mission manager state machine."""
from autorace_missions.behaviours import implemented
from autorace_missions.manager import ManagerParams, MissionManager, SignTracker, World
from autorace_missions.names import MISSION_SIGN, MISSIONS, parse_missions, SIGNS
import pytest


def test_parse_missions():
    assert parse_missions('all') == MISSIONS
    assert parse_missions('none') == () == parse_missions('false')
    assert parse_missions('tunnel,parking') == ('parking', 'tunnel')     # lap order
    assert parse_missions(['parking']) == ('parking',)
    with pytest.raises(ValueError):
        parse_missions('parking,rocket')
    assert set(MISSION_SIGN.values()) <= set(SIGNS)


def test_same_names_as_the_sim():
    sim = pytest.importorskip('autorace_sim.missions')
    assert sim.MISSIONS == MISSIONS


def test_sign_confirmation():
    tracker = SignTracker(window=1.0, confirm=3)
    tracker.add(0.0, 'stop', 0.5, 0.6)
    tracker.add(0.1, 'stop', 0.9, 0.6)           # too far: does not count
    tracker.add(0.2, 'stop', 0.5, 0.6)
    assert not tracker.confirmed('stop', 0.3)
    tracker.add(0.3, 'stop', 0.4, 0.6)
    assert tracker.confirmed('stop', 0.3)
    assert not tracker.confirmed('stop', 1.5)    # forgotten after the window


def feed(manager, sign, t0, n=4, distance=0.5):
    for k in range(n):
        manager.add_sign(t0 + 0.1 * k, sign, distance)


def test_mission_runs_then_lane_again():
    m = MissionManager(ManagerParams(missions='parking', placeholder_time=2.0))
    world = World()
    assert m.step(0.0, world).mode == 'follow' and m.state == 'lane'
    feed(m, 'parking', 1.0)
    cmd = m.step(1.4, world)
    assert m.state.startswith('parking') and cmd.speed_limit == m.p.placeholder_speed
    assert m.step(5.0, world).speed_limit == 0.0 and m.state == 'lane'   # done
    feed(m, 'parking', 6.0)
    m.step(6.4, world)
    assert m.state == 'lane'                     # cooldown: does not start again at once
    assert [text for _, text in m.log] == ['start parking', 'done parking']


def test_switched_off_missions_are_ignored():
    m = MissionManager(ManagerParams(missions='parking'))
    feed(m, 'stop', 0.0)                          # level crossing is off
    feed(m, 'tunnel', 0.0)
    m.step(0.4, World())
    assert m.state == 'lane'
    m = MissionManager(ManagerParams(missions='none'))
    feed(m, 'parking', 0.0)
    m.step(0.4, World(light='red'))
    assert m.state == 'lane'


def lights(manager, colour, t0, n=3, distance=0.5):
    for k in range(n):
        manager.add_light(t0 + 0.1 * k, colour, distance)


def test_light_confirmation():
    m = MissionManager(ManagerParams(missions='traffic_light'))
    m.add_light(0.0, 'red', 0.5)
    assert m.light(0.05) is None                  # one frame is not enough
    m.add_light(0.1, 'red', 0.5)
    assert m.light(0.15) == 'red'
    m.add_light(0.2, 'red', 1.5)                  # too far: ignored
    assert m.light(1.0) is None                   # forgotten after the window


def test_traffic_light_mission():
    params = ManagerParams(missions='traffic_light')
    m = MissionManager(params, implemented(params))
    world = World()
    lights(m, 'red', 1.0, distance=0.6)
    cmd = m.step(1.3, world)
    assert cmd.mode == 'follow' and cmd.speed_limit == params.approach_speed   # approach
    lights(m, 'red', 2.0, distance=0.3)
    assert m.step(2.3, world).mode == 'stop' and m.state == 'traffic_light: wait (red)'
    lights(m, 'yellow', 6.0, distance=0.3)
    assert m.step(6.3, world).mode == 'stop'
    lights(m, 'green', 7.0, distance=0.3)
    cmd = m.step(7.3, world)
    assert cmd.mode == 'follow' and cmd.speed_limit == 0.0 and m.state == 'traffic_light: go'
    m.step(8.8, world)                            # light out of view for > 1 s: done
    assert m.state == 'lane'
    assert [text for _, text in m.log] == ['start traffic_light', 'done traffic_light']


def test_green_without_its_start_is_not_trusted():
    params = ManagerParams(missions='traffic_light')
    m = MissionManager(params, implemented(params))
    lights(m, 'green', 0.0, distance=0.3)         # arrives during a green phase
    assert m.step(0.3, World()).mode == 'stop'    # unknown how long it stays green: wait
    for t, colour in ((1.0, 'red'), (6.0, 'yellow'), (7.0, 'green')):
        lights(m, colour, t, distance=0.3)
        command = m.step(t + 0.3, World())
    assert command.mode == 'follow' and m.state == 'traffic_light: go'


def test_traffic_light_lost_or_too_long():
    params = ManagerParams(missions='traffic_light', light_lost=3.0, light_max_wait=10.0)
    m = MissionManager(params, implemented(params))
    lights(m, 'red', 0.0, distance=0.3)
    assert m.step(0.3, World()).mode == 'stop'
    assert m.step(2.0, World()).mode == 'stop'    # not seen for a moment: still waits
    assert m.step(4.0, World()).mode == 'follow'  # not seen for 3 s: goes on
    m = MissionManager(params, implemented(params))
    for k in range(120):                          # red for ever
        m.add_light(0.1 * k, 'red', 0.3)
        command = m.step(0.1 * k, World())
    assert command.mode == 'follow' and command.speed_limit == 0.0   # gave up after 10 s


def test_fresh_green_from_too_far_waits_for_the_next():
    params = ManagerParams(missions='traffic_light')
    m = MissionManager(params, implemented(params))
    lights(m, 'yellow', 0.0, distance=0.6)
    m.step(0.3, World())
    lights(m, 'green', 1.0, distance=0.6)          # green starts while still far away
    cmd = m.step(1.3, World())
    assert cmd.speed_limit == params.approach_speed  # keeps approaching, does not go
    lights(m, 'green', 4.0, distance=0.3)          # at the waiting place, green is old now
    assert m.step(4.3, World()).mode == 'stop'
    m = MissionManager(params, implemented(params))
    lights(m, 'yellow', 0.0, distance=0.36)
    m.step(0.3, World())
    lights(m, 'green', 1.0, distance=0.36)         # green starts a few cm before the place
    m.step(1.3, World())
    lights(m, 'green', 1.5, n=2, distance=0.31)    # there 0.5 s later: still too late
    m.step(1.65, World())
    assert m.state != 'traffic_light: go'


def test_light_once_per_lap_and_only_on_the_right():
    params = ManagerParams(missions='traffic_light,parking')
    m = MissionManager(params, implemented(params))
    for k in range(3):
        m.add_light(0.1 * k, 'red', 0.3, bearing=0.6)    # a light on the left: other road
    m.step(0.3, World())
    assert m.state == 'lane'
    m.finished['traffic_light'] = 10.0
    lights(m, 'red', 40.0, distance=0.3)
    m.step(40.3, World())
    assert m.state == 'lane'                       # already passed this lap
    m.finished['parking'] = 50.0                    # another mission since then
    lights(m, 'red', 60.0, distance=0.3)
    m.step(60.3, World())
    assert m.state.startswith('traffic_light')


def test_no_mission_while_crossing_the_stop_line():
    m = MissionManager(ManagerParams(missions='traffic_light,intersection'))
    m.finished['traffic_light'] = 10.0
    feed(m, 'intersection', 11.0)
    assert m.step(11.5, World()).mode == 'follow' and m.active is None   # 1.5 s after the light
    feed(m, 'intersection', 14.2)
    m.step(14.6, World())
    assert m.active is not None and m.active.name == 'intersection'


def test_intersection_sign_only_on_the_right():
    m = MissionManager(ManagerParams(missions='intersection'))
    for k in range(4):
        m.add_sign(0.1 * k, 'intersection', 0.7, bearing=0.5)     # to the left: ignored
    assert m.step(0.4, World()).mode == 'follow' and m.active is None
    for k in range(4):
        m.add_sign(1.0 + 0.1 * k, 'intersection', 0.7, bearing=-0.3)
    m.step(1.4, World())
    assert m.active is not None and m.active.name == 'intersection'


def test_next_mission_takes_over_a_preemptible_one():
    from autorace_missions.manager import Command, Mission

    class Long(Mission):
        name = 'intersection'
        done_part = False

        def step(self, now, world):
            return Command('follow', 0.08)

        def preemptible(self):
            return self.done_part

    p = ManagerParams(missions='intersection,parking')
    long = Long(p)
    m = MissionManager(p, {'intersection': long})
    w = World()
    for t in (0.0, 0.1, 0.2):
        m.add_sign(t, 'intersection', 0.5)
    m.step(0.2, w)
    assert m.active is long
    for t in (1.0, 1.1, 1.2):
        m.add_sign(t, 'parking', 0.5)
    m.step(1.2, w)
    assert m.active is long                      # not yet: its essential part is not done
    long.done_part = True
    m.step(1.3, w)
    assert m.active.name == 'parking' and m.log[-2][1] == 'done intersection (next mission)'


def test_lap_order_after_a_mission():
    p = ManagerParams(missions='all')
    m = MissionManager(p)
    w = World()
    m.last_done = 'intersection'
    assert m.expected('intersection', 2) == ['construction', 'parking']
    assert m.expected('tunnel', 2) == ['traffic_light', 'intersection']
    for t in (0.0, 0.1, 0.2):
        m.add_sign(t, 'tunnel', 0.5)              # a wrong sign right after the intersection
    assert m.triggered(0.2, w) is None
    for t in (0.0, 0.1, 0.2):
        m.add_sign(t, 'parking', 0.5)             # the construction can be missed
    assert m.triggered(0.2, w) == 'parking'
    m.p.lap_order = False
    assert m.triggered(0.2, w) == 'parking'


def test_a_mission_that_gave_up_does_not_move_the_lap_order():
    from autorace_missions.manager import Mission

    class GiveUp(Mission):
        name = 'traffic_light'

        def step(self, now, world):
            self.failed = True
            return None

    p = ManagerParams(missions='all')
    m = MissionManager(p, {'traffic_light': GiveUp(p)})
    m.last_done = 'level_crossing'
    w = World()
    w.light = 'red'
    m.light = lambda now: 'red'                    # a (wrong) confirmed light
    m.step(1.0, w)
    m.step(1.1, w)
    assert m.last_done == 'level_crossing' and 'gave up' in m.log[-1][1]
