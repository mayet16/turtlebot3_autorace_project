"""T08.7: driving through the tunnel by lidar (NumPy + OpenCV, no ROS, no learning).

The AutoRace 2020 tunnel is a room of ~2 x 2 m with walls (0.25 m high: the lidar sees them),
no lines and three round obstacles (r = 0.1 m) inside. The robot enters through a 0.34 m
opening and leaves through another one, on the left of the room, turned by 90 deg. Its position
relative to the entrance is known from the track (a parameter); the obstacles are not.

  map     an occupancy grid in odometry (cell 0.03 m) around the room. Scan points mark their
          cell; a cell is occupied after `hits` marks (one wrong ray does not block the way).
  plan    A* (8 neighbours) from the robot to the goal. Cells closer than `inflate` to an
          occupied cell are blocked (the robot's half width + a margin); closer than `soft`
          they cost extra, more the closer, so the path keeps to the middle of free space
          (distance transform). Unknown cells are free, but the path must stay inside the
          room (and the exit opening): `allowed`, from the known geometry; else the shortest
          path can lead out of the entrance and around the room.
  follow  pure pursuit: steer to the path point `lookahead` ahead (in the mission).
"""
import heapq
import math

import cv2
import numpy as np


def scan_points_robot(ranges, angle_min, angle_increment, lidar_x=-0.032, max_range=2.5):
    """Scan -> points in the robot (base_footprint) frame, N x 2."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(len(r)) * angle_increment
    ok = np.isfinite(r) & (r > 0.05) & (r < max_range)
    return np.stack([lidar_x + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1)


def to_odom(points, pose):
    """Robot-frame points -> odometry frame."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * points[:, 0] - s * points[:, 1],
                     y + s * points[:, 0] + c * points[:, 1]], 1)


def clearance(points):
    """Distance from the robot centre to the nearest scan point."""
    return float(np.min(np.linalg.norm(points, axis=1))) if len(points) else math.inf


class GridPlanner:
    """Occupancy grid in odometry and an A* path planner on it."""

    def __init__(self, centre, size=3.4, cell=0.03, hits=2, inflate=0.12, soft=0.30,
                 soft_cost=4.0, goal_radius=0.3):
        self.cell, self.hits, self.goal_radius = cell, hits, goal_radius
        self.n = int(round(size / cell))
        self.origin = np.asarray(centre, float) - size / 2
        self.count = np.zeros((self.n, self.n), np.int32)        # [row = y, col = x]
        self.allowed = np.ones((self.n, self.n), bool)           # cells the path may use
        self.inflate, self.soft, self.soft_cost = inflate, soft, soft_cost

    def index(self, xy):
        ij = np.floor((np.asarray(xy, float) - self.origin) / self.cell).astype(int)
        return ij[..., 1], ij[..., 0]                            # row, col

    def inside(self, r, c):
        return (r >= 0) & (r < self.n) & (c >= 0) & (c < self.n)

    def centres(self):
        """Odometry coordinates of the cell centres: (x, y) arrays [row, col]."""
        c = self.origin[0] + (np.arange(self.n) + 0.5) * self.cell
        r = self.origin[1] + (np.arange(self.n) + 0.5) * self.cell
        return np.meshgrid(c, r)

    def add(self, points_odom):
        """Mark the cells of scan points (odometry frame)."""
        r, c = self.index(points_odom)
        ok = self.inside(r, c)
        np.add.at(self.count, (r[ok], c[ok]), 1)

    def costs(self):
        """Return the cost of each cell: inf where blocked, 1 + extra near obstacles."""
        free = (self.count < self.hits).astype(np.uint8)
        dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * self.cell
        cost = 1.0 + self.soft_cost * np.clip((self.soft - dist) / (self.soft - self.inflate),
                                              0.0, 1.0)
        cost[(dist < self.inflate) | ~self.allowed] = np.inf
        return cost

    def plan(self, start, goal):
        """Return an A* path (list of odometry points) from start to goal, or None."""
        cost = self.costs()
        s, g = (tuple(int(v) for v in self.index(xy)) for xy in (start, goal))
        if not (self.inside(*s) and self.inside(*g)):
            return None
        cost[s] = 1.0                                            # the robot may be near a wall
        if not np.isfinite(cost[g]):
            # the goal cell is blocked (the opening is a little off): the nearest free cell
            # within goal_radius
            rows, cols = np.nonzero(np.isfinite(cost))
            d = np.hypot(rows - g[0], cols - g[1]) * self.cell
            if not len(d) or d.min() > self.goal_radius:
                return None
            k = int(np.argmin(d))
            g = (int(rows[k]), int(cols[k]))
        steps = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                 (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        best = {s: 0.0}
        parent = {}
        todo = [(0.0, s)]
        while todo:
            _, node = heapq.heappop(todo)
            if node == g:
                break
            for dr, dc, d in steps:
                nxt = (node[0] + dr, node[1] + dc)
                if not (0 <= nxt[0] < self.n and 0 <= nxt[1] < self.n):
                    continue
                step = d * cost[nxt]
                if not np.isfinite(step):
                    continue
                total = best[node] + step
                if total < best.get(nxt, np.inf):
                    best[nxt] = total
                    parent[nxt] = node
                    h = math.hypot(nxt[0] - g[0], nxt[1] - g[1])
                    heapq.heappush(todo, (total + h, nxt))
        if g not in best:
            return None
        path = [g]
        while path[-1] != s:
            path.append(parent[path[-1]])
        path.reverse()
        return [self.origin + (np.array([c, r]) + 0.5) * self.cell for r, c in path]


def pursuit_point(path, here, lookahead):
    """Point lookahead further along the path than the path point nearest to here."""
    pts = np.array(path)
    i = int(np.argmin(np.linalg.norm(pts - here, axis=1)))
    seg = np.linalg.norm(np.diff(pts[i:], axis=0), axis=1)
    run = np.concatenate([[0.0], np.cumsum(seg)])
    j = int(np.searchsorted(run, lookahead))
    return pts[min(i + j, len(pts) - 1)]
