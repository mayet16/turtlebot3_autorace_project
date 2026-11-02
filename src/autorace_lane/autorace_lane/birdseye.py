"""Bird's-eye view (inverse perspective mapping) of the floor in front of the robot.

For every cell of a metric grid on the floor (robot frame base_footprint: x forward, y left,
z = 0) we compute once which image pixel sees it, from the camera model and the camera pose.
Then cv2.remap builds the top view of each new image in about a millisecond.

Unlike a homography fitted by hand on 4 points (the ROBOTIS extrinsic calibration), this map is
exact for any lens, including the distorted real camera and the Gazebo wide-angle lens, and
its pixels have a known size in metres.

Top-view layout: row 0 = farthest (x_max), last row = nearest (x_min); column 0 = leftmost
(+y_half), last column = rightmost (-y_half); one pixel = `resolution` metres.
"""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class View:
    x_min: float = 0.10      # m ahead of base_footprint (nearest floor shown)
    x_max: float = 0.80      # m (farthest)
    y_half: float = 0.40     # m to each side
    resolution: float = 0.005  # m per pixel

    @property
    def shape(self):
        return (int(round((self.x_max - self.x_min) / self.resolution)),
                int(round(2 * self.y_half / self.resolution)))


def mount_pose(x, y, z, pitch):
    """Optical frame pose in base_footprint for a camera at (x, y, z) tilted down by pitch.

    Returns (R, t): R columns are the optical axes (x right, y down, z forward) in the base
    frame, t is the camera position.
    """
    c, s = np.cos(pitch), np.sin(pitch)
    forward = np.array([c, 0.0, -s])
    right = np.array([0.0, -1.0, 0.0])
    down = np.cross(forward, right)
    return np.stack([right, down, forward], axis=1), np.array([x, y, z], dtype=np.float64)


def quaternion_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class BirdsEye:

    def __init__(self, camera, rotation, translation, view=View()):
        self.camera, self.view = camera, view
        self.rotation = np.asarray(rotation, dtype=np.float64)
        self.translation = np.asarray(translation, dtype=np.float64)
        rows, cols = view.shape
        xs, ys = self.cell_centres()
        gx, gy = np.meshgrid(xs, ys, indexing='ij')
        floor = np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], axis=1)

        pixels = camera.project(self.to_optical(floor))
        valid = np.isfinite(pixels).all(axis=1)
        valid &= (pixels[:, 0] >= 0) & (pixels[:, 0] <= camera.width - 1)
        valid &= (pixels[:, 1] >= 0) & (pixels[:, 1] <= camera.height - 1)
        pixels[~valid] = -1.0
        self.map_x = pixels[:, 0].reshape(rows, cols).astype(np.float32)
        self.map_y = pixels[:, 1].reshape(rows, cols).astype(np.float32)
        self.valid = valid.reshape(rows, cols)
        self.coverage = float(valid.mean())

    def cell_centres(self):
        v = self.view
        rows, cols = v.shape
        return (v.x_max - (np.arange(rows) + 0.5) * v.resolution,
                v.y_half - (np.arange(cols) + 0.5) * v.resolution)

    def to_optical(self, points):
        """N x 3 points in base_footprint -> directions in the optical frame."""
        return (np.asarray(points, dtype=np.float64) - self.translation) @ self.rotation

    def warp(self, image):
        return cv2.remap(image, self.map_x, self.map_y, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0)

    # top-view pixel <-> floor metres
    def to_metres(self, row, col):
        v = self.view
        return v.x_max - (row + 0.5) * v.resolution, v.y_half - (col + 0.5) * v.resolution

    def to_pixel(self, x, y):
        v = self.view
        return (v.x_max - x) / v.resolution - 0.5, (v.y_half - y) / v.resolution - 0.5

    def footprint(self):
        """Outline (image pixels) of the floor area shown in the top view, for debug drawing."""
        v = self.view
        n = 30
        xs = np.linspace(v.x_min, v.x_max, n)
        ys = np.linspace(-v.y_half, v.y_half, n)
        edge = np.concatenate([
            np.stack([xs, np.full(n, v.y_half)], 1),
            np.stack([np.full(n, v.x_max), ys[::-1]], 1),
            np.stack([xs[::-1], np.full(n, -v.y_half)], 1),
            np.stack([np.full(n, v.x_min), ys], 1)])
        pts = np.concatenate([edge, np.zeros((len(edge), 1))], axis=1)
        pixels = self.camera.project(self.to_optical(pts))
        return pixels[np.isfinite(pixels).all(axis=1)]
