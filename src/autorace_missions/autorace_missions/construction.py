"""T08.4: construction barriers from the lidar, and a path through the gaps (NumPy, no ROS).

The AutoRace construction zone is a double-wide road (0.49 m between the lines) with three
barriers (boxes 0.25 x 0.10 m, across the road) that each close one half of it, alternately:
a slalom with gaps of 0.23-0.26 m for the 0.178 m wide burger.

  barriers  the lidar sees the front face of a barrier as a short straight run of points.
            The first ones mapped are faces ahead with a parallel face (the robot may still
            be turning into the zone); later ones must be inside the road corridor.
            Scan points (odometry frame) are split where neighbours are more than
            split_gap apart; a run 0.12-0.32 m long and straight (PCA) is a barrier face.
            Faces are kept in a map (merged when their centres are closer than merge_dist,
            the endpoints averaged), because a barrier is often hidden behind another one.
  road      the faces are square to the road: the road direction is the normal of the
            faces (averaged), pointing from where the robot started towards the barriers.
  side      a barrier closes the half of the road its centre is in. The middle of the road
            is taken as the mean lateral position of the barriers (they alternate), or the
            robot's position when only one is mapped. The gap is on the other side.
  path      for each barrier, two waypoints on the gap's centre line, gap_offset beside the
            barrier's free end: wp_before ahead of the face and wp_after behind the back,
            so the robot drives through each gap straight along the road.
"""
from dataclasses import dataclass, field
import math

import numpy as np


@dataclass
class BarrierParams:
    max_range: float = 1.3        # m, scan points further away are ignored
    split_gap: float = 0.06       # m, a larger jump between neighbour points starts a new run
    face_min: float = 0.12        # m, length of a barrier face (seen in part: 0.12 .. 0.32)
    face_max: float = 0.32
    straightness: float = 0.03    # m, max RMS distance of the points from their line
    corridor: float = 0.45        # m, half width of the road around the robot's path
    merge_dist: float = 0.12      # m, faces closer than this are the same barrier
    thickness: float = 0.10       # m, barrier depth along the road
    gap_offset: float = 0.13      # m, path beside the barrier's free end
    wp_before: float = 0.13       # m, waypoint ahead of the face
    wp_after: float = 0.12        # m, waypoint behind the back of the barrier
    lidar_x: float = -0.032       # m, lidar position in base_footprint (burger)


@dataclass
class Barrier:
    a: np.ndarray                 # face endpoints, odometry frame
    b: np.ndarray
    seen: int = 1
    passed: bool = False

    @property
    def centre(self):
        return (self.a + self.b) / 2

    @property
    def direction(self):
        d = self.b - self.a
        return d / max(np.linalg.norm(d), 1e-9)


def scan_points(ranges, angle_min, angle_increment, pose, p):
    """Scan -> points in the odometry frame (N x 2), in angle order, within max_range."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(len(r)) * angle_increment
    ok = np.isfinite(r) & (r > 0.05) & (r < p.max_range)
    x, y, yaw = pose
    lx, ly = x + p.lidar_x * math.cos(yaw), y + p.lidar_x * math.sin(yaw)
    return np.stack([lx + r[ok] * np.cos(yaw + a[ok]), ly + r[ok] * np.sin(yaw + a[ok])], 1)


def faces(points, p):
    """Split points (in scan order) into runs; return the straight runs of barrier length.

    Each face is (endpoint a, endpoint b) of the line fitted to its points.
    """
    if len(points) < 3:
        return []
    jumps = np.linalg.norm(np.diff(points, axis=0), axis=1) > p.split_gap
    starts = np.concatenate([[0], np.nonzero(jumps)[0] + 1])
    ends = np.concatenate([starts[1:], [len(points)]])
    # the scan wraps around: join the last run to the first one if they touch
    runs = [points[s:e] for s, e in zip(starts, ends)]
    if len(runs) > 1 and np.linalg.norm(points[-1] - points[0]) <= p.split_gap:
        runs[0] = np.concatenate([runs[-1], runs[0]])
        runs.pop()
    out = []
    for run in runs:
        if len(run) < 4:
            continue
        mean = run.mean(axis=0)
        _, sv, vt = np.linalg.svd(run - mean, full_matrices=False)
        direction = vt[0]
        t = (run - mean) @ direction
        length = t.max() - t.min()
        rms = sv[1] / math.sqrt(len(run))
        if p.face_min <= length <= p.face_max and rms <= p.straightness:
            out.append((mean + t.min() * direction, mean + t.max() * direction))
    return out


@dataclass
class BarrierMap:
    p: BarrierParams = field(default_factory=BarrierParams)
    barriers: list = field(default_factory=list)
    heading: float = None         # robot heading when the map was started (road direction)
    start: np.ndarray = None      # robot position then

    def add_scan(self, ranges, angle_min, angle_increment, pose):
        """Add the barrier faces of one scan, inside the road corridor ahead."""
        if self.heading is None:
            self.heading, self.start = pose[2], np.array(pose[:2], dtype=float)
        here = np.array(pose[:2])
        found = faces(scan_points(ranges, angle_min, angle_increment, pose, self.p), self.p)
        if not self.barriers:
            # the robot may still be turning into the zone: the first barriers are the faces
            # ahead that have a parallel face (the road direction then comes from them)
            h = np.array([math.cos(pose[2]), math.sin(pose[2])])
            units = [(b - a) / np.linalg.norm(b - a) for a, b in found]
            for (a, b), u in zip(found, units):
                ahead = ((a + b) / 2 - here) @ h > 0
                if ahead and any(abs(u @ v) > math.cos(0.35) for v in units if v is not u):
                    self.merge(a, b)
            return
        road, normal = self.road()
        for a, b in found:
            c = (a + b) / 2
            if abs((c - here) @ normal) > self.p.corridor or (c - here) @ road < -0.05:
                continue
            # a face square to the road only (not a line along it: walls, other objects)
            if abs((b - a) @ road) > 0.5 * np.linalg.norm(b - a):
                continue
            self.merge(a, b)

    def merge(self, a, b):
        c = (a + b) / 2
        for m in self.barriers:
            if np.linalg.norm(m.centre - c) <= self.p.merge_dist:
                if (b - a) @ m.direction < 0:
                    a, b = b, a
                # keep the longest view of each end: a hidden part grows when seen later
                k = m.seen / (m.seen + 1)
                ma, mb = m.a, m.b
                m.a = ma if np.linalg.norm(ma - c) > np.linalg.norm(a - c) + 0.02 else \
                    k * ma + (1 - k) * a
                m.b = mb if np.linalg.norm(mb - c) > np.linalg.norm(b - c) + 0.02 else \
                    k * mb + (1 - k) * b
                m.seen += 1
                return m
        self.barriers.append(Barrier(np.asarray(a, float), np.asarray(b, float)))
        return self.barriers[-1]

    def road(self):
        """Return the unit road direction (face normal, the way the robot drives) and its left."""
        h = np.array([math.cos(self.heading), math.sin(self.heading)]) \
            if self.heading is not None else np.array([1.0, 0.0])
        if self.barriers and self.start is not None:
            # the barriers are ahead: this does not depend on the heading at the start (the
            # robot may still be turning into the zone, across the road)
            ahead = np.mean([m.centre for m in self.barriers], axis=0) - self.start
            if np.linalg.norm(ahead) > 0.05:
                h = ahead / np.linalg.norm(ahead)
        d = np.zeros(2)
        for m in self.barriers:
            n = np.array([-m.direction[1], m.direction[0]])
            n = n if n @ h >= 0 else -n
            d += m.seen * n
        d = d / np.linalg.norm(d) if np.linalg.norm(d) > 0 else h
        return d, np.array([-d[1], d[0]])

    def waypoints(self, pose):
        """Path through the gaps (odometry frame), from the robot on, as a list of points."""
        if not self.barriers:
            return []
        road, left = self.road()
        p = self.p
        lat = [m.centre @ left for m in self.barriers]
        middle = np.mean(lat) if len(lat) > 1 and np.ptp(lat) > 0.1 else self.start @ left
        out = []
        for m in sorted(self.barriers, key=lambda m: m.centre @ road):
            s_face = min(m.a @ road, m.b @ road)
            ends = sorted([m.a, m.b], key=lambda e: e @ left)
            if m.centre @ left > middle:            # closes the left half: pass on the right
                lateral = ends[0] @ left - p.gap_offset
            else:
                lateral = ends[1] @ left + p.gap_offset
            for s in (s_face - p.wp_before, s_face + p.thickness + p.wp_after):
                out.append(s * road + lateral * left)
        return out

    def ahead(self, pose, distance):
        """Return True if a mapped barrier face is within distance ahead along the road."""
        road, _ = self.road()
        here = np.array(pose[:2])
        return any(0 < (m.centre - here) @ road <= distance for m in self.barriers)

    def last_end(self):
        """Road coordinate of the back of the last barrier (None without barriers)."""
        if not self.barriers:
            return None
        road, _ = self.road()
        return max(max(m.a @ road, m.b @ road) for m in self.barriers) + self.p.thickness
