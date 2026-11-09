"""Camera models: which image pixel sees a 3D direction.

Directions are given in the camera OPTICAL frame (z forward, x right, y down) and pixels
are (u right, v down), as in ROS camera_info and OpenCV.

- Pinhole: K + plumb_bob distortion D. It is used for the real camera (raw images, D from
  the calibration) and for the sim pi_cam_rect (D = 0). With D, the bird's-eye map undistorts
  and warps in a single remap, so no separate rectification step is needed.
- WideAngle: the ROBOTIS burger_cam lens in Gazebo, r = c1 * f * fun(theta / c2), scaled so
  that half the horizontal field of view reaches the image border (<scale_to_hfov>). Its
  published camera_info is a pinhole model and does not describe this lens.
"""
import cv2
import numpy as np


class Pinhole:

    def __init__(self, k, d, width, height):
        self.k = np.asarray(k, dtype=np.float64).reshape(3, 3)
        self.d = np.zeros(5) if d is None or len(d) == 0 else np.asarray(d, np.float64).ravel()
        self.width, self.height = int(width), int(height)
        self.max_radius = self.valid_radius()

    def valid_radius(self, keep=0.9, limit=5.0):
        """Largest tan(angle off the axis) the radial distortion polynomial maps correctly.

        With strong barrel distortion (real TB3 camera: k1 -0.33) r_d = r (1 + k1 r^2 + k2 r^4
        + k3 r^6) has a maximum (here at 55 deg) and then falls, even below zero: steeper rays
        land back inside the image, on the wrong side (the floor right in front of the robot
        was mapped to the ceiling lights at the top of the image: a false white line, 9 Nov).
        Rays are kept past the maximum only while r_d stays above keep * maximum.
        """
        k1, k2 = self.d[0], self.d[1] if len(self.d) > 1 else 0.0
        k3 = self.d[4] if len(self.d) > 4 else 0.0
        r = np.linspace(1e-3, limit, 50000)
        rd = r * (1 + k1 * r**2 + k2 * r**4 + k3 * r**6)
        falling = np.nonzero(np.gradient(rd, r) <= 0)[0]
        if len(falling) == 0:
            return limit
        top = falling[0]
        below = np.nonzero(rd[top:] < keep * rd[top])[0]
        return float(r[top + below[0]]) if len(below) else limit

    @classmethod
    def from_camera_info(cls, msg):
        return cls(msg.k, msg.d, msg.width, msg.height)

    def project(self, directions):
        """N x 3 directions -> N x 2 pixels (NaN when behind the camera)."""
        d = np.asarray(directions, dtype=np.float64)
        front = d[:, 2] > 1e-6
        pixels = np.full((len(d), 2), np.nan)
        if front.any():
            # past max_radius the polynomial distortion model folds back: reject those rays
            ok = front.copy()
            ok[front] = np.hypot(d[front, 0], d[front, 1]) / d[front, 2] < self.max_radius
            p, _ = cv2.projectPoints(d[ok].reshape(-1, 1, 3), np.zeros(3), np.zeros(3),
                                     self.k, self.d)
            pixels[ok] = p.reshape(-1, 2)
        return pixels


class WideAngle:

    FUNCTIONS = {'tan': np.tan, 'sin': np.sin, 'id': lambda a: a}

    def __init__(self, width, height, hfov, c1, c2, f=1.0, fun='tan'):
        self.width, self.height = int(width), int(height)
        self.c1, self.c2, self.f = c1, c2, f
        self.fun = self.FUNCTIONS[fun]
        # pixels per unit of lens radius: half the hfov reaches half the image width
        self.scale = (width / 2.0) / (c1 * f * self.fun(hfov / 2.0 / c2))

    def project(self, directions):
        d = np.asarray(directions, dtype=np.float64)
        lateral = np.hypot(d[:, 0], d[:, 1])
        theta = np.arctan2(lateral, d[:, 2])          # angle from the optical axis
        r = self.scale * self.c1 * self.f * self.fun(theta / self.c2)
        with np.errstate(invalid='ignore', divide='ignore'):
            u = np.where(lateral > 1e-12, r * d[:, 0] / lateral, 0.0) + self.width / 2.0
            v = np.where(lateral > 1e-12, r * d[:, 1] / lateral, 0.0) + self.height / 2.0
        return np.stack([u, v], axis=1)


def from_preset(cfg):
    """Camera model of a preset of autorace_sim/config/cameras.yaml."""
    if cfg['type'] == 'pinhole':
        k = [[cfg['fx'], 0, cfg['cx']], [0, cfg['fy'], cfg['cy']], [0, 0, 1]]
        return Pinhole(k, cfg.get('distortion'), cfg['width'], cfg['height'])
    lens = cfg['lens']
    return WideAngle(cfg['width'], cfg['height'], lens['hfov'], lens['c1'], lens['c2'],
                     lens.get('f', 1.0), lens.get('fun', 'tan'))
