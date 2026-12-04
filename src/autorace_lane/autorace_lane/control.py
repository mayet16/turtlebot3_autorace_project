"""T06: lane following control (NumPy, no ROS).

Pure pursuit on the detected centre path
  The robot steers towards a point of the path at the look-ahead distance Ld. The arc through
  the robot (heading along x) and that point (x, y) has curvature
      kappa = 2 y / (x^2 + y^2)
  and the turn rate is w = v * kappa. Pure pursuit uses the path AHEAD, which the camera sees
  well. In the 25 cm-radius corners, the lane at the robot itself is out of view (T05 finding).
  Ld grows with speed (Ld = L0 + k v): far enough for stability, near enough to cut corners
  less.

Speed
  v = min(v_max, sqrt(a_lat / kappa_path), w_max / |kappa|) * confidence factor
  kappa_path is the largest curvature of the path within the preview distance, so the robot
  slows down BEFORE a curve, not in it. The acceleration and turn-rate changes are limited.

Path memory
  Each new centre path is stored in the odometry frame and joined to the part of the previous
  path that is now NEARER to the robot than the new one starts. The camera does not see the
  floor right in front of the robot (from ~0.25 m with the lab camera level), but the robot
  saw it a moment ago. With this near part, the look-ahead can be shortened in tight curves
  (Ld = L0 / (1 + c * kappa_path)), which stops the corner cutting of pure pursuit.
  When the lane is lost for a moment (glare, gap, junction), the robot keeps driving on the
  remembered path for up to `memory_time` seconds, slower, then stops.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class ControlParams:
    v_max: float = 0.12            # m/s (TB3 burger limit 0.22)
    w_max: float = 1.8             # rad/s (limit 2.84)
    a_lat: float = 0.04            # m/s^2, lateral acceleration in curves (r 0.25 m -> 0.1 m/s)
    accel: float = 0.4             # m/s^2, speed change limit
    w_accel: float = 6.0           # rad/s^2, turn-rate change limit
    lookahead: float = 0.28        # m, L0
    lookahead_gain: float = 0.6    # s, k: Ld = L0 + k v
    lookahead_min: float = 0.12
    lookahead_curve_gain: float = 0.25  # m, c: Ld = (L0 + k v) / (1 + c kappa_path)
    lookahead_max: float = 0.45
    preview: float = 0.45          # m of path checked for curves ahead
    # m; 0.08 = 3-point circle (ignores kinks, max_path_curvature); 0 = Part I demo bend measure
    curvature_circle: float = 0.08
    min_path: float = 0.10         # m, shorter paths are not followed
    memory_time: float = 0.8       # s, drive on the remembered path when the lane is lost
    memory_speed: float = 0.5      # speed factor on the remembered path
    fresh_age: float = 0.25        # s, paths from images younger than this count as fresh
    min_confidence_speed: float = 0.5   # speed factor at confidence 0


def path_length(path):
    return float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))) if len(path) > 1 else 0.0


def lookahead_point(path, distance):
    """Return the first path point at `distance` from the robot (origin), interpolated.

    If the whole path is nearer, its last point is returned.
    """
    d = np.linalg.norm(path, axis=1)
    beyond = np.nonzero(d >= distance)[0]
    if len(beyond) == 0:
        return path[-1]
    i = beyond[0]
    if i == 0:
        return path[0]
    a, b = path[i - 1], path[i]
    da, db = d[i - 1], d[i]
    t = (distance - da) / (db - da) if db > da else 1.0
    return a + t * (b - a)


def pursuit_curvature(target):
    x, y = target
    return 2.0 * y / max(x * x + y * y, 1e-6)


def max_path_curvature(path, preview, window=0.10, circle=0.0):
    """Return the largest |curvature| in the first `preview` metres (turn per arc length).

    circle = 0: turn between path directions `window` apart (Part I). One kink in the
    detected path (a fold of a few mm) reads as a 5 cm radius here, so the robot slowed down
    for bends that are not there (30 Nov bag: 90th percentile 20.6 1/m, track 4.7 1/m).
    circle > 0: circle through the path points at s - circle, s, s + circle (path resampled
    every 1 cm): exact on a true arc, a fold of a few mm hardly moves it (bag: 6.2 1/m).
    """
    if len(path) < 3:
        return 0.0
    if circle > 0:
        return circle_path_curvature(path, preview, circle)
    seg = np.diff(path, axis=0)
    seg_len = np.linalg.norm(seg, axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg_len)])
    angle = np.unwrap(np.arctan2(seg[:, 1], seg[:, 0]))
    s_mid = (s[:-1] + s[1:]) / 2
    keep = s_mid <= preview
    s_mid, angle = s_mid[keep], angle[keep]
    best = 0.0
    for i in range(len(s_mid)):
        j = np.searchsorted(s_mid, s_mid[i] + window)
        if j < len(s_mid) and s_mid[j] - s_mid[i] > 0.5 * window:
            best = max(best, abs(angle[j] - angle[i]) / (s_mid[j] - s_mid[i]))
    return best


def circle_path_curvature(path, preview, half):
    """Largest curvature of the circles through points half before and after each point."""
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    half = min(half, s[-1] / 2.5)                 # short paths: a smaller circle
    if half < 0.02:
        return 0.0
    q = np.arange(0.0, s[-1], 0.01)
    p = np.stack([np.interp(q, s, path[:, 0]), np.interp(q, s, path[:, 1])], axis=1)
    h = int(round(half / 0.01))
    keep = q[h:len(q) - h] <= preview
    if not keep.any():
        return 0.0
    a, b, c = p[:len(p) - 2 * h][keep], p[h:len(p) - h][keep], p[2 * h:][keep]
    ab, bc, ca = (np.linalg.norm(b - a, axis=1), np.linalg.norm(c - b, axis=1),
                  np.linalg.norm(a - c, axis=1))
    cross = np.abs((b - a)[:, 0] * (c - a)[:, 1] - (b - a)[:, 1] * (c - a)[:, 0])
    return float((2 * cross / np.maximum(ab * bc * ca, 1e-9)).max())


def rate_limit(previous, wanted, max_rate, dt):
    return previous + np.clip(wanted - previous, -max_rate * dt, max_rate * dt)


class LaneController:

    def __init__(self, params=None):
        self.p = params or ControlParams()
        self.v = 0.0
        self.w = 0.0
        self.memory = None          # last path, odom frame (N x 2)
        self.memory_time = None     # time it was seen (s)
        self.confidence = 0.0
        self.target = None          # last target, robot frame (for display)
        self.state = 'waiting'

    def update_path(self, path_odom, confidence, now, robot_pose=None):
        """Store a new detection: centre path already transformed to the odom frame.

        With robot_pose, the remembered path between the robot and the start of the new path
        is kept in front of the new path.
        """
        if path_odom is None or len(path_odom) < 2 or path_length(path_odom) < self.p.min_path:
            return
        if self.memory is not None and robot_pose is not None:
            old = to_robot(self.memory, robot_pose)
            new_start = to_robot(path_odom[:1], robot_pose)[0]
            # old points ahead of the robot and nearer than the new path, and close to it
            keep = (old[:, 0] > -0.05) & (np.linalg.norm(old, axis=1) <
                                          np.linalg.norm(new_start) - 0.02)
            near = self.memory[keep]
            if len(near) and np.linalg.norm(near[-1] - path_odom[0]) < 0.08:
                path_odom = np.concatenate([near, path_odom])
        self.memory, self.memory_time, self.confidence = path_odom, now, confidence

    def command(self, robot_pose, now, dt, blocked=False):
        """Compute the velocity (v, w) for the robot at robot_pose = (x, y, yaw) in odom."""
        v_wanted, w_wanted = 0.0, 0.0
        age = None if self.memory_time is None else now - self.memory_time
        if self.memory is not None and age <= self.p.memory_time:
            path = to_robot(self.memory, robot_pose)
            path = path[path[:, 0] > -0.05]               # parts already behind are dropped
            if path_length(path) >= self.p.min_path:
                kappa_path = max_path_curvature(path, self.p.preview,
                                                circle=self.p.curvature_circle)
                ld = (self.p.lookahead + self.p.lookahead_gain * self.v) / (
                    1 + self.p.lookahead_curve_gain * kappa_path)
                ld = np.clip(ld, self.p.lookahead_min, self.p.lookahead_max)
                self.target = lookahead_point(path, ld)
                kappa = pursuit_curvature(self.target)
                v_wanted = min(self.p.v_max,
                               np.sqrt(self.p.a_lat / max(kappa_path, 1e-6)),
                               self.p.w_max / max(abs(kappa), 1e-6))
                c = self.p.min_confidence_speed
                v_wanted *= c + (1 - c) * self.confidence
                fresh = age < self.p.fresh_age
                if not fresh:
                    v_wanted *= self.p.memory_speed
                w_wanted = float(np.clip(v_wanted * kappa, -self.p.w_max, self.p.w_max))
                self.state = 'following' if fresh else 'memory'
            else:
                self.state = 'end of path'
        else:
            self.state = 'lane lost' if self.memory is not None else 'waiting'
        if blocked:
            v_wanted, w_wanted, self.state = 0.0, 0.0, 'obstacle'
        return self.smooth(v_wanted, w_wanted, dt)

    def smooth(self, v_wanted, w_wanted, dt):
        """Apply the acceleration limits and return the new (v, w)."""
        self.v = float(rate_limit(self.v, v_wanted, self.p.accel, dt))
        self.w = float(rate_limit(self.w, w_wanted, self.p.w_accel, dt))
        return self.v, self.w


def to_odom(points, pose):
    x, y, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    return np.stack([x + c * points[:, 0] - s * points[:, 1],
                     y + s * points[:, 0] + c * points[:, 1]], axis=1)


def to_robot(points, pose):
    x, y, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    dx, dy = points[:, 0] - x, points[:, 1] - y
    return np.stack([c * dx + s * dy, -s * dx + c * dy], axis=1)
