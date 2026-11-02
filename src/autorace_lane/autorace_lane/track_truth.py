"""Ground truth of the AutoRace 2020 track, from its floor texture (simulation only).

The track floor is a 4 m x 4 m plane textured with course.png, centred on the world origin
and rotated by 180 deg (world file: pose 0 0 0 0 0 -3.14). Image column u grows towards -x
and row v towards +y:
    u = (2 - x) / 4 * width,    v = (y + 2) / 4 * height
From the texture we get the exact yellow and white lines and the lane centreline. For any
robot pose we can then compute the true lateral offset and heading of the lane, to score
a detector in metres (T05 benchmark, T07 metrics, Part II comparison and auto-labelling).
"""
import cv2
import numpy as np

SIZE = 4.0     # m, side of the course plane


class TrackTruth:

    def __init__(self, texture_path, lane_width=0.22):
        img = cv2.imread(texture_path)
        if img is None:
            raise FileNotFoundError(texture_path)
        self.height, self.width = img.shape[:2]
        self.px = np.array([SIZE / self.width, SIZE / self.height])     # m per pixel (u, v)
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        self.yellow = cv2.inRange(hsv, (20, 100, 100), (35, 255, 255)) > 0
        self.white = cv2.inRange(hsv, (0, 0, 180), (180, 40, 255)) > 0
        self.centre_points, self.centre_dirs = self._centreline(lane_width)
        centre = np.full((self.height, self.width), 255, np.uint8)
        u, v = self.to_texture(self.centre_points[:, 0], self.centre_points[:, 1])
        centre[v.astype(int), u.astype(int)] = 0
        self.distance['centre'] = cv2.distanceTransform(centre, cv2.DIST_L2, 5) * float(
            np.mean(self.px))

    # world <-> texture
    def to_texture(self, x, y):
        u = (2.0 - np.asarray(x)) / SIZE * self.width
        return u, (np.asarray(y) + 2.0) / SIZE * self.height

    def to_world(self, u, v):
        return 2.0 - (np.asarray(u) + 0.5) * self.px[0], (np.asarray(v) + 0.5) * self.px[1] - 2.0

    def _centreline(self, lane_width):
        """Find the points halfway between a yellow and a white line, and the lane direction.

        Distance transforms give, for each texture pixel, the distance to the nearest yellow and
        nearest white pixel. The centreline is where both are equal and add up to about one
        lane width. Its direction is the one that keeps yellow on the LEFT (driving direction).
        """
        px = float(np.mean(self.px))
        dy = cv2.distanceTransform((~self.yellow).astype(np.uint8), cv2.DIST_L2, 5) * px
        dw = cv2.distanceTransform((~self.white).astype(np.uint8), cv2.DIST_L2, 5) * px
        self.distance = {'yellow': dy, 'white': dw}     # m to the nearest line pixel
        # the lane is 0.22 m wide on most of the track and wider in some places
        between = (np.abs(dy - dw) < 1.0 * px) & (dy + dw > 0.6 * lane_width) & (dy + dw < 0.45)
        v, u = np.nonzero(between)
        self.centre_width = (dy + dw)[v, u]               # lane width at each centre point
        x, y = self.to_world(u, v)
        points = np.stack([x, y], axis=1)
        # direction: perpendicular to the gradient of (dw - dy). dw - dy is large near yellow,
        # so the gradient points across the lane towards yellow, i.e. to the driver's left
        gy, gx = np.gradient(cv2.GaussianBlur(dw - dy, (5, 5), 0))
        across_u, across_v = gx[v, u], gy[v, u]
        # texture axes -> world axes (u -> -x, v -> +y)
        across = np.stack([-across_u, across_v], axis=1)
        across /= np.linalg.norm(across, axis=1, keepdims=True) + 1e-12
        # across = the driver's left; forward = left rotated by -90 deg
        forward = np.stack([across[:, 1], -across[:, 0]], axis=1)
        return points, forward

    def lane_at(self, x, y, yaw, max_distance=0.15):
        """Return the true lane geometry for a robot pose: (lateral_offset, heading) or None.

        Same conventions as autorace_interfaces/Lane: offset > 0 when the lane centre is to
        the left of the robot; heading > 0 when the lane direction is to the left of the robot.
        """
        d = np.linalg.norm(self.centre_points - [x, y], axis=1)
        i = np.argmin(d)
        if d[i] > max_distance:
            return None
        near = d < d[i] + 0.03
        direction = self.centre_dirs[near].mean(axis=0)
        direction /= np.linalg.norm(direction)
        lane_yaw = np.arctan2(direction[1], direction[0])
        heading = (lane_yaw - yaw + np.pi) % (2 * np.pi) - np.pi
        left = np.array([-np.sin(lane_yaw), np.cos(lane_yaw)])
        offset = float(np.dot(self.centre_points[i] - [x, y], left))
        return offset, float(heading)

    def line_distance(self, name, points):
        """Distance (m) from world points (N x 2) to the true yellow / white line or centre."""
        u, v = self.to_texture(points[:, 0], points[:, 1])
        u = np.clip(u.astype(int), 0, self.width - 1)
        v = np.clip(v.astype(int), 0, self.height - 1)
        return self.distance[name][v, u]

    def direction_at(self, points):
        """Driving direction (unit vectors) of the true centreline nearest to each point."""
        d = np.linalg.norm(self.centre_points[None] - points[:, None], axis=2)
        return self.centre_dirs[np.argmin(d, axis=1)]

    def benchmark_points(self, width_range=(0.19, 0.27), clearance=0.25):
        """Return the indices of centre points on ordinary lane sections.

        Kept: standard lane width, and no other centre point with a different direction within
        `clearance` (excludes junctions, the parking lot and places where two roads meet).
        """
        ok = (self.centre_width > width_range[0]) & (self.centre_width < width_range[1])
        keep = []
        for i in np.nonzero(ok)[0]:
            d = np.linalg.norm(self.centre_points - self.centre_points[i], axis=1)
            near = d < clearance
            if (self.centre_dirs[near] @ self.centre_dirs[i] > 0.5).all():
                keep.append(i)
        return np.array(keep)

    def top_view_masks(self, birdseye, x, y, yaw):
        """Render the true yellow / white masks in the top-view grid of a robot at (x, y, yaw)."""
        xs, ys = birdseye.cell_centres()
        gx, gy = np.meshgrid(xs, ys, indexing='ij')
        wx = x + gx * np.cos(yaw) - gy * np.sin(yaw)
        wy = y + gx * np.sin(yaw) + gy * np.cos(yaw)
        u, v = self.to_texture(wx, wy)
        out = {}
        for name, mask in (('yellow', self.yellow), ('white', self.white)):
            out[name] = cv2.remap(mask.astype(np.uint8) * 255, (u - 0.5).astype(np.float32),
                                  (v - 0.5).astype(np.float32), cv2.INTER_LINEAR) > 127
        return out
