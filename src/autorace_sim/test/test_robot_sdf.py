"""Camera presets produce a valid robot SDF with the requested camera."""
import math
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from autorace_sim.robot_sdf import (add_ground_truth, build_robot_sdf, horizontal_fov,
                                    load_presets)
import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PRESETS = load_presets(os.path.join(PKG, 'config', 'cameras.yaml'))


@pytest.fixture(scope='module')
def stock_sdf():
    path = os.path.join(get_package_share_directory('turtlebot3_gazebo'),
                        'models', 'turtlebot3_burger_cam', 'model.sdf')
    with open(path) as f:
        return f.read()


def camera(sdf):
    root = ET.fromstring(sdf)
    sensors = root.findall('.//link[@name="camera_link"]/sensor')
    assert len(sensors) == 1
    return root.find('.//link[@name="camera_link"]'), sensors[0]


@pytest.mark.parametrize('name', sorted(PRESETS))
def test_preset_builds_valid_sdf(stock_sdf, name):
    cfg = PRESETS[name]
    link, sensor = camera(build_robot_sdf(stock_sdf, cfg))
    assert sensor.find('topic').text == 'camera/image_raw'
    assert sensor.find('gz_frame_id').text == 'camera_rgb_optical_frame'
    assert int(sensor.find('camera/image/width').text) == cfg['width']
    assert link.find('pose').text.split()[:3] == [str(cfg['x']), str(cfg['y']), str(cfg['z'])]
    assert float(sensor.find('pose').text.split()[4]) == cfg['pitch']


def test_pinhole_matches_calibration(stock_sdf):
    cfg = PRESETS['pi_cam_rect']
    _, sensor = camera(build_robot_sdf(stock_sdf, cfg))
    assert sensor.get('type') == 'camera'
    assert float(sensor.find('camera/lens/intrinsics/fx').text) == cfg['fx']
    assert float(sensor.find('camera/lens/intrinsics/cy').text) == cfg['cy']
    # 400 px wide with fx 190 -> about 93 deg, like the real rectified images
    assert math.degrees(horizontal_fov(cfg)) == pytest.approx(92.9, abs=0.5)


def test_stock_keeps_robotis_lens(stock_sdf):
    _, sensor = camera(build_robot_sdf(stock_sdf, PRESETS['burger_cam']))
    assert sensor.get('type') == 'wideanglecamera'


def test_world_models_exist():
    world = ET.parse(os.path.join(PKG, 'worlds', 'autorace_2020.sdf')).getroot()
    uris = [u.text for u in world.iter('uri') if u.text.startswith('model://')]
    assert uris
    for uri in uris:
        assert os.path.isfile(os.path.join(PKG, 'models', uri[len('model://'):], 'model.sdf')), uri


def test_ground_truth_plugin(stock_sdf):
    root = ET.fromstring(add_ground_truth(build_robot_sdf(stock_sdf, PRESETS['burger_cam'])))
    names = [p.get('name') for p in root.find('model').findall('plugin')]
    assert 'gz::sim::systems::PosePublisher' in names
