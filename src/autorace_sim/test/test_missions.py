"""T08.0: mission world (switching missions on/off, Harmonic adaptations, referee geometry)."""
import math
import os
import xml.etree.ElementTree as ET

from autorace_sim.mission_world_node import bar_down, light_colour
from autorace_sim.missions import (BAR_DOWN, mission_world, MISSIONS, model_footprint,
                                   object_footprints, OBJECTS, parked_in, parked_robot_pose,
                                   parse_missions, polygon_distance, robot_polygon)
import numpy as np
import pytest

PKG = os.path.join(os.path.dirname(__file__), '..')
MODELS = os.path.join(PKG, 'models', 'turtlebot3_autorace_2020')


@pytest.fixture(scope='module')
def world():
    with open(os.path.join(PKG, 'worlds', 'autorace_2020.sdf')) as f:
        return f.read()


def names_in(text):
    root = ET.fromstring(text)                                  # must stay valid XML
    names = {m.get('name') for m in root.iter('model')}
    names |= {u.text.rsplit('/', 1)[-1] for u in root.iter('uri') if 'autorace_2020' in u.text}
    return names


def test_parse_missions():
    assert parse_missions('all') == MISSIONS == parse_missions('true')
    assert parse_missions('none') == () == parse_missions('false') == parse_missions('')
    assert parse_missions('tunnel, traffic_light') == ('traffic_light', 'tunnel')  # lap order
    with pytest.raises(ValueError):
        parse_missions('traffic_light,rocket')


def test_no_missions_keeps_only_the_track(world):
    names = names_in(mission_world(world, ()))
    assert 'course' in names
    for objects in OBJECTS.values():
        assert not names & set(objects)


@pytest.mark.parametrize('mission', MISSIONS)
def test_one_mission_only(world, mission):
    names = names_in(mission_world(world, (mission,)))
    for other, objects in OBJECTS.items():
        if other != mission:
            assert not names & set(objects), other
    if mission == 'traffic_light':
        assert {'traffic_light_red', 'traffic_light_yellow', 'traffic_light_green'} <= names
    elif mission == 'parking':
        assert 'parked_robot' in names


def test_arrow_and_parked_slot(world):
    left = names_in(mission_world(world, MISSIONS, arrow='left', parked_slot='right'))
    assert 'traffic_left' in left and 'traffic_right' not in left
    fp = object_footprints(mission_world(world, MISSIONS, 'left', 'right'), MODELS,
                           ['traffic_left', 'parked_robot'])
    # the left arrow stands where the right one does (model pose offset fixed)
    assert np.allclose(fp['traffic_left'][0].mean(axis=0), (1.08, -0.728), atol=0.02)
    x, y, _ = parked_robot_pose('right')
    assert abs(np.vstack(fp['parked_robot']).mean(axis=0)[0] - x) < 0.05


def test_only_the_lit_lamp_is_visible(world):
    text = mission_world(world, ('traffic_light',))
    fp = object_footprints(text, MODELS, ['traffic_light_red', 'traffic_light_green'])
    assert len(fp['traffic_light_red']) == 1 and fp['traffic_light_green'] == []   # hidden


def test_light_and_bar_cycles():
    colours = [light_colour(t, 0.0) for t in np.arange(0.0, 11.0, 0.5)]
    assert colours.count('red') == 10 and colours.count('yellow') == 2
    assert colours.count('green') == 10
    assert bar_down(0.0, 0.0) and not bar_down(10.5, 0.0) and bar_down(20.5, 0.0)


def test_polygon_distance_and_contact():
    square = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], float)
    assert polygon_distance(square, square + [1.5, 0]) == pytest.approx(0.5)
    assert polygon_distance(square, square + [0.5, 0.5]) == 0.0
    bar = model_footprint(MODELS, 'traffic_bar', BAR_DOWN)
    # robot driving along x towards the bar (across the road at x = -0.8)
    assert polygon_distance(robot_polygon(-0.75, 1.26, math.pi), bar[0]) == 0.0
    assert polygon_distance(robot_polygon(-0.55, 1.26, math.pi), bar[0]) > 0.05


def test_parked_inside_slot():
    x, y, yaw = parked_robot_pose('left')
    assert parked_in(robot_polygon(x, y, yaw), 'left')
    assert not parked_in(robot_polygon(x - 0.12, y, yaw), 'left')
