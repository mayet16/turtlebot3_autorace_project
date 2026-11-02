"""Bird's-eye geometry: a floor point must land in the right top-view cell, for every lens."""
import os

from autorace_lane.birdseye import BirdsEye, mount_pose, quaternion_matrix, View
from autorace_lane.camera_models import from_preset, Pinhole
import numpy as np
import pytest
import yaml

SIM_PRESETS = os.path.join(os.path.dirname(__file__), '..', '..', 'autorace_sim', 'config',
                           'cameras.yaml')
REAL = os.path.join(os.path.dirname(__file__), '..', 'config', 'calibration',
                    'tb3_camera_800x600.yaml')


def cameras():
    with open(SIM_PRESETS) as f:
        presets = yaml.safe_load(f)
    with open(REAL) as f:
        c = yaml.safe_load(f)
    real = Pinhole(c['camera_matrix']['data'], c['distortion_coefficients']['data'],
                   c['image_width'], c['image_height'])
    return {'burger_cam': from_preset(presets['burger_cam']),
            'pi_cam_rect': from_preset(presets['pi_cam_rect']),
            'real_distorted': real}


CAMERAS = cameras()


def test_mount_pose_is_a_rotation():
    rotation, _ = mount_pose(0.07, 0.0, 0.15, 0.4)
    assert np.allclose(rotation.T @ rotation, np.eye(3))
    assert np.linalg.det(rotation) == pytest.approx(1.0)
    # optical z (viewing direction) points forward and down
    assert rotation[0, 2] > 0 and rotation[2, 2] < 0


def test_quaternion_matches_mount_pose():
    # TF of autorace_sim: camera_link pitched, optical frame rotated (-90 deg roll, -90 deg yaw)
    q = (-0.5, 0.5, -0.5, 0.5)
    assert np.allclose(quaternion_matrix(*q), mount_pose(0, 0, 0, 0.0)[0], atol=1e-6)


@pytest.mark.parametrize('name', sorted(CAMERAS))
@pytest.mark.parametrize('pitch', [0.0, 0.35])
def test_floor_point_round_trip(name, pitch):
    """Paint one floor point in a synthetic camera image; it must appear at its cell."""
    camera = CAMERAS[name]
    view = View(0.15, 0.6, 0.3, 0.005)
    birdseye = BirdsEye(camera, *mount_pose(0.076, 0.0, 0.093, pitch), view)
    for x, y in [(0.25, 0.0), (0.35, 0.10), (0.30, -0.12)]:
        row, col = np.round(birdseye.to_pixel(x, y)).astype(int)
        if not birdseye.valid[row, col]:
            continue
        x, y = birdseye.to_metres(row, col)      # centre of that cell
        # where the cell samples the image = where the camera sees the floor point
        u, v = birdseye.map_x[row, col], birdseye.map_y[row, col]
        expected = camera.project(birdseye.to_optical([[x, y, 0.0]]))[0]
        assert np.allclose([u, v], expected, atol=0.7)


@pytest.mark.parametrize('name', sorted(CAMERAS))
def test_straight_floor_line_stays_straight(name):
    """Render a floor line through the camera, warp back: it must be a straight column."""
    camera = CAMERAS[name]
    view = View(0.20, 0.60, 0.25, 0.005)
    birdseye = BirdsEye(camera, *mount_pose(0.076, 0.0, 0.093, 0.0), view)
    image = np.zeros((camera.height, camera.width), np.uint8)
    xs = np.linspace(0.18, 0.65, 2000)
    for y_line in (0.10, -0.10):
        pts = np.stack([xs, np.full_like(xs, y_line), np.zeros_like(xs)], 1)
        pix = camera.project(birdseye.to_optical(pts))
        for u, v in np.round(pix[np.isfinite(pix).all(1)]).astype(int):
            if 0 <= u < camera.width and 0 <= v < camera.height:
                image[max(v - 1, 0):v + 2, max(u - 1, 0):u + 2] = 255
    top = birdseye.warp(image)
    for y_line in (0.10, -0.10):
        col = birdseye.to_pixel(0.0, y_line)[1]
        rows = [r for r in range(top.shape[0]) if birdseye.valid[r].any()]
        found = []
        for r in rows:
            cols = np.nonzero(top[r, int(col) - 15:int(col) + 16] > 100)[0]
            if len(cols):
                found.append(cols.mean() + int(col) - 15)
        assert len(found) > 0.5 * len(rows)
        # within 2 cm of the true line everywhere
        assert np.max(np.abs(np.array(found) - col)) * view.resolution < 0.02


def test_scaled_camera_sees_the_same_directions():
    """400x300 from the 800x600 calibration: every direction lands on the scaled pixel."""
    k = [380.6, 0, 426.7, 0, 380.7, 277.9, 0, 0, 1]
    d = [-0.333, 0.141, 0.0002, -0.0009, -0.032]
    full = Pinhole(k, d, 800, 600)
    half = full.scaled(400, 300)
    directions = np.array([[0.0, 0.2, 1.0], [-0.5, 0.3, 1.0], [0.6, -0.1, 1.0]])
    expected = (full.project(directions) + 0.5) * 0.5 - 0.5
    assert half.width == 400 and half.height == 300
    assert np.allclose(half.project(directions), expected, atol=1e-6)
