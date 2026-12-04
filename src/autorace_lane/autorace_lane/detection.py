"""T05: lane detection in the bird's-eye view (OpenCV + NumPy, no ROS).

Input: the metric top view of birdseye.py (5 mm per pixel). Output: the two lines and the
lane centre, in metres in the robot frame (x forward, y left).

1. Colour masks that adapt to the lighting
   A fixed brightness threshold (V > 180) fails when the light changes. We compare each
   pixel with the local road brightness instead: background = median of V over ~10 cm, and
   contrast = V - background. A line is a thin strip clearly brighter than the road around it.
     yellow: hue in [yellow_hue], saturation > yellow_s_min, contrast > yellow_contrast
     white:  saturation < white_s_max, contrast > white_contrast
   mask_mode 'hsv' keeps the plain fixed thresholds (the ROBOTIS method), for comparison.
   White areas wider than a line (e.g. the white construction blocks) are removed with a
   morphological opening ("top-hat"): a real line is about 2.5 cm wide.

2. Line walker
   Each line is followed from the robot outwards in 2 cm steps. The direction is re-estimated
   at every step from the line pixels around the predicted point. Row-by-row sliding windows
   fail in the AutoRace hairpins, where the lines turn sideways or back in the top view; the
   walker follows a line in any direction and coasts over gaps (dashed lines).
   The walk starts at the line pixel nearest to where the line was in the previous frame, or
   by default half a lane width left (yellow) or right (white) of the robot.

3. Lane centre
   Each line is shifted by half a lane width towards the inside of the lane (yellow is the left
   border, white the right one). With both lines, the two centre estimates are averaged where
   they agree. If they disagree (junction, wrong line), the preferred line is followed. From the
   centre path we get the lateral offset and heading at the robot (extrapolated to x = 0) and
   the curvature (circle fit), and a confidence in 0..1.
"""
from dataclasses import dataclass, field

import cv2
import numpy as np

NONE, LEFT, RIGHT, BOTH = 0, 1, 2, 3


@dataclass
class LaneParams:
    mask_mode: str = 'adaptive'            # 'adaptive' (local contrast) or 'hsv' (fixed)
    yellow_hue: tuple = (15, 40)           # OpenCV hue 0..180
    yellow_s_min: int = 80
    yellow_contrast: int = 40
    white_s_max: int = 60
    white_contrast: int = 50
    background_size: float = 0.10          # m, window of the local road brightness
    # fixed thresholds of mask_mode 'hsv' (HSV low / high)
    yellow_low: tuple = (15, 80, 80)
    yellow_high: tuple = (40, 255, 255)
    white_low: tuple = (0, 0, 180)
    white_high: tuple = (180, 60, 255)
    max_line_width: float = 0.045          # m, wider white areas are not lines
    white_balance: bool = False            # grey-world colour correction before the masks

    lane_width: float = 0.22               # m, between the line centres (measured in T04)
    step: float = 0.02                     # m, walker step
    search_radius: float = 0.03            # m
    start_radius: float = 0.12             # m, max distance of the first point from its guess
    recovery_radius: float = 0.30          # m, wider search when both lines were lost
    min_points: int = 4                    # walked points to accept a line
    max_gap: float = 0.12                  # m, longest gap crossed (dashed lines)
    max_length: float = 1.5                # m, walk at most this far
    two_way: bool = True                   # walk both ways from the first point
    orient_lines: bool = True              # travel direction from the side of the robot
    side_margin: float = 0.05              # m, ... when it is at least this far beside the line
    agree: float = 0.06                    # m, max gap between the two centre estimates
    min_agree: float = 0.15                # m, the estimates must agree at least this far
    prefer_line: str = 'white'             # followed when the lines disagree (keep right)
    fit_length: float = 0.15               # m of centre path for the straight-line fit
    straight_curvature: float = 0.5        # 1/m, below: lane treated as straight
    curvature_length: float = 0.30         # m of centre path used for the curvature
    # line direction over +-span points for the centre shift (1 = Part I demo, 2 = since 4 Dec)
    offset_span: int = 2


@dataclass
class LaneResult:
    status: int = NONE
    confidence: float = 0.0
    lateral_offset: float = float('nan')
    heading_error: float = float('nan')
    curvature: float = float('nan')
    lane_width: float = float('nan')
    yellow: np.ndarray = None              # N x 2 walked points (x, y), metres
    white: np.ndarray = None
    centre: np.ndarray = None              # N x 2 centre path, near to far
    masks: dict = field(default_factory=dict)


def resample(path, step):
    """Polyline -> points every `step` metres along it."""
    if path is None or len(path) < 2:
        return path
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] < step:
        return path
    t = np.arange(0.0, s[-1] + 1e-9, step)
    return np.stack([np.interp(t, s, path[:, 0]), np.interp(t, s, path[:, 1])], axis=1)


def offset_path(line, distance, span=1):
    """Shift a polyline sideways: distance > 0 = to the left of the walking direction.

    The direction at each point is taken from the points span steps before and after it.
    span 1 (Part I): a few mm of noise in the walked line turn the direction by several degrees,
    which the 14 cm lever moves the shifted point by 1-3 cm: folds and false sharp bends in
    single-line centre paths (30 Nov bag: half of them). span 2 smooths this (offset_span).
    """
    if line is None or len(line) < 2:
        return None
    if span > 1:
        i = np.arange(len(line))
        tangent = line[np.minimum(i + span, len(line) - 1)] - line[np.maximum(i - span, 0)]
    else:
        tangent = np.gradient(line, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True) + 1e-9
    return line + distance * np.stack([-tangent[:, 1], tangent[:, 0]], axis=1)


def circle_fit(points):
    """Least-squares circle (algebraic Kasa fit): (centre, radius), radius inf if straight."""
    mean = points.mean(axis=0)
    p = points - mean                      # centred data: better conditioned
    # (almost) collinear points: the fit is degenerate, the path is straight
    spread = np.linalg.svd(p, compute_uv=False)
    if len(spread) < 2 or spread[1] < 0.003 * spread[0]:
        return mean, np.inf
    x, y = p[:, 0], p[:, 1]
    a = np.stack([x, y, np.ones_like(x)], axis=1)
    (d, e, f), *_ = np.linalg.lstsq(a, -(x ** 2 + y ** 2), rcond=None)
    centre = np.array([-d / 2, -e / 2])
    r2 = centre @ centre - f
    return centre + mean, (np.sqrt(r2) if r2 > 0 else np.inf)


def circle_curvature(points):
    """Signed curvature (1/m, > 0 = bends left) of points walked in order."""
    if points is None or len(points) < 4:
        return float('nan')
    centre, radius = circle_fit(points)
    if not np.isfinite(radius) or radius > 50:      # straight
        return 0.0
    # side of the centre relative to the walking direction gives the sign
    direction = points[-1] - points[0]
    to_centre = centre - points[0]
    side = np.sign(direction[0] * to_centre[1] - direction[1] * to_centre[0])
    return float(side / radius)


def project_onto(polyline, points):
    """Closest point of a polyline to each point.

    Returns (closest points, distances, arc position of the closest points in metres).
    """
    a, b = polyline[:-1], polyline[1:]
    ab = b - a
    seg_len = np.linalg.norm(ab, axis=1)
    t = np.einsum('ijk,jk->ij', points[:, None, :] - a[None], ab) / np.maximum(seg_len ** 2, 1e-12)
    t = np.clip(t, 0.0, 1.0)
    closest = a[None] + t[..., None] * ab[None]
    d = np.linalg.norm(points[:, None, :] - closest, axis=2)
    j = np.argmin(d, axis=1)
    i = np.arange(len(points))
    arc = np.concatenate([[0.0], np.cumsum(seg_len)])[j] + t[i, j] * seg_len[j]
    return closest[i, j], d[i, j], arc


def robot_side(line):
    """Side of the robot (origin) relative to a polyline walked in order: +1 left, -1 right.

    Taken at the line segment nearest to the robot.
    """
    seg = np.diff(line, axis=0)
    mid = (line[:-1] + line[1:]) / 2
    i = int(np.argmin(np.linalg.norm(mid, axis=1)))
    cross = seg[i, 0] * (-mid[i, 1]) - seg[i, 1] * (-mid[i, 0])
    return 1 if cross > 0 else -1


def side_distance(line):
    """Distance of the robot (origin) from the straight line through the nearest segment."""
    seg = np.diff(line, axis=0)
    mid = (line[:-1] + line[1:]) / 2
    i = int(np.argmin(np.linalg.norm(mid, axis=1)))
    return abs(seg[i, 0] * mid[i, 1] - seg[i, 1] * mid[i, 0]) / max(np.linalg.norm(seg[i]), 1e-9)


def orient(line, yellow, margin):
    """Line in the travel direction, from its point nearest to the robot on.

    The robot drives with the yellow line on its left and the white one on its right. A line
    that crosses the view sideways (hairpin) can be walked either way; in the wrong direction
    the lane centre would be put on the outer side of the line, on the other road. The side
    is only trusted when the robot is at least `margin` beside the line (a line straight
    ahead of the robot keeps the walked order: away from the robot).
    """
    if (len(line) >= 2 and side_distance(line) >= margin
            and robot_side(line) != (-1 if yellow else 1)):
        line = line[::-1]
    return line[int(np.argmin(np.linalg.norm(line, axis=1))):]


class LaneDetector:

    def __init__(self, birdseye, params=None):
        self.bev = birdseye
        self.p = params or LaneParams()
        self.res = birdseye.view.resolution
        self.last_start = {'yellow': None, 'white': None}
        self.lost = True
        self.small = np.ones((3, 3), np.uint8)
        # where each line is expected first: half a lane width to the side, at the nearest
        # distance the camera can see there (the floor right in front may be out of view)
        half = self.p.lane_width / 2
        self.default_start = {'yellow': np.array([self.nearest_visible_x(half), half]),
                              'white': np.array([self.nearest_visible_x(-half), -half])}

    def nearest_visible_x(self, y):
        col = int(round(self.bev.to_pixel(0.0, y)[1]))
        rows = np.nonzero(self.bev.valid[:, min(max(col, 0), self.bev.valid.shape[1] - 1)])[0]
        if len(rows) == 0:
            return self.bev.view.x_min + 0.03
        return float(self.bev.to_metres(rows.max(), col)[0]) + 0.02

    # 1. masks
    def balance(self, top_bgr):
        """Grey-world white balance: scale B, G, R so that their means over the floor agree.

        A colour cast of the camera (white balance, warm or cold light) makes the white lines
        coloured: their saturation rises above white_s_max and their hue moves towards yellow.
        The floor is grey or black, so its mean colour should be neutral; the lines (the
        brightest pixels) are left out of the mean.
        """
        pixels = top_bgr[self.bev.valid].reshape(-1, 3).astype(np.float32)
        value = pixels.max(axis=1)
        floor = pixels[value <= np.percentile(value, 70)]
        mean = (floor if len(floor) else pixels).mean(axis=0) + 1.0
        gain = np.clip(mean.mean() / mean, 0.5, 2.0)
        return np.clip(top_bgr * gain, 0, 255).astype(np.uint8)

    def masks(self, top_bgr):
        if self.p.white_balance:
            top_bgr = self.balance(top_bgr)
        hsv = cv2.cvtColor(top_bgr, cv2.COLOR_BGR2HSV)
        h, s, v = cv2.split(hsv)
        p = self.p
        if p.mask_mode == 'hsv':
            yellow = cv2.inRange(hsv, tuple(p.yellow_low), tuple(p.yellow_high))
            white = cv2.inRange(hsv, tuple(p.white_low), tuple(p.white_high))
        else:
            k = 2 * int(p.background_size / self.res / 2) + 1
            background = cv2.medianBlur(v, k)
            contrast = cv2.subtract(v, background)
            yellow = ((h >= p.yellow_hue[0]) & (h <= p.yellow_hue[1]) & (s > p.yellow_s_min)
                      & (contrast > p.yellow_contrast)).astype(np.uint8) * 255
            white = ((s < p.white_s_max) & (contrast > p.white_contrast)).astype(np.uint8) * 255
        out = {}
        for name, mask in (('yellow', yellow), ('white', white)):
            mask[~self.bev.valid] = 0
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.small)
            if name == 'white':
                size = 2 * int(p.max_line_width / self.res / 2) + 1
                wide = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((size, size), np.uint8))
                mask = cv2.subtract(mask, cv2.dilate(wide, self.small))
            out[name] = mask
        return out

    # 2. walker
    def pixels_near(self, mask, centre, radius):
        """Line pixels (metres, N x 2) within radius of centre: only a small window is read."""
        row, col = self.bev.to_pixel(centre[0], centre[1])
        r = int(np.ceil(radius / self.res)) + 1
        r0, c0 = max(int(row) - r, 0), max(int(col) - r, 0)
        window = mask[r0:int(row) + r + 2, c0:int(col) + r + 2]
        rows, cols = np.nonzero(window)
        if len(rows) == 0:
            return np.empty((0, 2))
        x, y = self.bev.to_metres(rows + r0, cols + c0)
        points = np.stack([x, y], axis=1)
        return points[np.linalg.norm(points - centre, axis=1) < radius]

    def in_view(self, point):
        v = self.bev.view
        if not (v.x_min <= point[0] <= v.x_max and abs(point[1]) <= v.y_half):
            return False
        row, col = self.bev.to_pixel(point[0], point[1])
        rows, cols = self.bev.valid.shape
        return self.bev.valid[min(max(int(row), 0), rows - 1), min(max(int(col), 0), cols - 1)]

    def centre_of_line(self, mask, guess, iterations=2):
        """Centre of the line pixels around guess (mean shift: re-centre the search circle).

        A single mean is pulled towards the side of the line where the circle started; moving
        the circle to the mean and averaging again converges to the middle of the line.
        """
        centre = np.asarray(guess, dtype=np.float64)
        for _ in range(iterations):
            near = self.pixels_near(mask, centre, self.p.search_radius)
            if len(near) < 3:
                return None
            centre = near.mean(axis=0)
        return centre

    def initial_direction(self, mask, start):
        """Local direction of the line at its first point, pointing away from the robot.

        Starting straight ahead (+x) fails when the line crosses the view steeply (hairpins):
        the first steps along the line then look like sideways moves and are rejected.
        """
        near = self.pixels_near(mask, start, 2 * self.p.search_radius)
        if len(near) < 5:
            return np.array([1.0, 0.0])
        direction = np.linalg.svd(near - near.mean(axis=0), full_matrices=False)[2][0]
        away = np.dot(direction, start)              # robot at the origin
        if away < 0 or (abs(away) < 0.3 * np.linalg.norm(start) and direction[0] < 0):
            direction = -direction
        return direction

    def walk(self, mask, expected_start, radius, start_mask=None):
        """Walk the line in mask from its pixel nearest to expected_start (in start_mask)."""
        candidates = self.pixels_near(mask if start_mask is None else start_mask,
                                      expected_start, radius)
        if len(candidates) == 0:
            return None
        nearest = candidates[np.argmin(np.linalg.norm(candidates - expected_start, axis=1))]
        current = self.centre_of_line(mask, nearest)
        if current is None:
            return None
        direction = self.initial_direction(mask, current)
        ahead = self.walk_from(mask, current, direction)
        if self.p.two_way:
            # also the other way: a line crossing the view sideways may go on both sides
            behind = self.walk_from(mask, current, -direction)
            ahead = np.concatenate([behind[:0:-1], ahead])
        return ahead if len(ahead) >= self.p.min_points else None

    def walk_from(self, mask, current, direction):
        """Points of the line walked from current in direction (N x 2, current first)."""
        walked, misses = [current], 0
        for _ in range(int(self.p.max_length / self.p.step)):
            predicted = current + self.p.step * direction
            if not self.in_view(predicted):
                break
            new = self.centre_of_line(mask, predicted)
            move = None if new is None else new - current
            # accept only if it moves forward along the line (not pulled back at a line end)
            if move is not None and np.dot(move, direction) > 0.3 * self.p.step:
                direction = 0.5 * direction + 0.5 * move / np.linalg.norm(move)
                direction /= np.linalg.norm(direction)
                current = new
                walked.append(current)
                misses = 0
            else:
                # no line ahead (gap of a dashed line, or the end of the line): coast straight
                misses += 1
                current = predicted
                if misses * self.p.step > self.p.max_gap:
                    break
        return np.array(walked)

    def find_line(self, name, mask):
        default = self.default_start[name]
        # (mask to start in, where to start, how far from it) tried in order
        attempts = []
        if self.last_start[name] is not None:
            attempts.append((mask, self.last_start[name], self.p.start_radius))
        attempts.append((mask, default, self.p.start_radius))
        if self.lost:
            # both lines lost last time: wider search, on the correct side of the robot
            side = mask.copy()
            centre_col = int(round(self.bev.to_pixel(0.0, -0.05 if name == 'yellow' else 0.05)[1]))
            if name == 'yellow':
                side[:, centre_col:] = 0              # keep y > -0.05 (left part of the image)
            else:
                side[:, :centre_col] = 0
            attempts.append((side, default, self.p.recovery_radius))
        for candidates, guess, radius in attempts:
            line = self.walk(mask, guess, radius, candidates)
            if line is not None and self.p.orient_lines:
                line = orient(line, name == 'yellow', self.p.side_margin)
                if len(line) < self.p.min_points:
                    line = None
            if line is not None:
                self.last_start[name] = line[0]
                return line
        self.last_start[name] = None
        return None

    # 3. centre
    def detect(self, top_bgr, masks=None):
        """Lane from the top view; masks: white / yellow masks from elsewhere (Part II U-Net)."""
        r = LaneResult()
        r.masks = self.masks(top_bgr) if masks is None else masks
        r.yellow = self.find_line('yellow', r.masks['yellow'])
        r.white = self.find_line('white', r.masks['white'])
        half = self.p.lane_width / 2
        paths = {}
        if r.yellow is not None:
            paths['yellow'] = resample(offset_path(r.yellow, -half, self.p.offset_span),
                                       self.p.step)
        if r.white is not None:
            paths['white'] = resample(offset_path(r.white, half, self.p.offset_span),
                                      self.p.step)
        self.lost = not paths
        if not paths:
            return r

        if len(paths) == 2:
            r.status = BOTH
            # reference = longer estimate; compare it with the other one point by point
            ref_name = max(paths, key=lambda n: len(paths[n]))
            ref, other = paths[ref_name], paths['white' if ref_name == 'yellow' else 'yellow']
            closest, gap, arc = project_onto(other, ref)
            other_len = np.sum(np.linalg.norm(np.diff(other, axis=0), axis=1))
            inside = (arc > 1e-6) & (arc < other_len - 1e-6)    # where the other one exists
            overlap = np.nonzero(inside)[0]
            if len(overlap):                          # first contiguous run only
                breaks = np.nonzero(np.diff(overlap) > 1)[0]
                overlap = overlap[:breaks[0] + 1] if len(breaks) else overlap
            agree = gap[overlap] < self.p.agree
            k = len(agree) if agree.all() else int(np.argmin(agree))
            if k * self.p.step >= self.p.min_agree and agree[:3].all():
                both = overlap[:k]
                centre = (ref[both] + closest[both]) / 2
                if k == len(agree) and both[-1] + 1 < len(ref):
                    # the reference line continues further: append it, shifted to join smoothly
                    tail = ref[both[-1] + 1:] + (centre[-1] - ref[both[-1]])
                    centre = np.concatenate([centre, tail])
                r.centre = resample(centre, self.p.step)
                # lane width: distance between the two lines where both are seen
                _, line_gap, _ = project_onto(r.white, r.yellow)
                r.lane_width = float(np.median(line_gap))
                r.confidence = min(1.0, 0.5 + 0.5 * k / len(agree))
            else:
                # the two lines do not describe the same lane: follow the better one. A line
                # walked over less than half the length of the other one is probably a piece
                # of another road; with similar lengths (junction), prefer_line decides.
                lengths = {n: len(paths[n]) for n in paths}
                longer = max(lengths, key=lengths.get)
                shorter = min(lengths, key=lengths.get)
                name = longer if lengths[shorter] < 0.5 * lengths[longer] else self.p.prefer_line
                r.centre = paths[name]
                r.status = LEFT if name == 'yellow' else RIGHT
                r.confidence = 0.4
        else:
            name = next(iter(paths))
            r.centre = paths[name]
            r.status = LEFT if name == 'yellow' else RIGHT
            r.confidence = 0.6 * min(1.0, len(r.centre) * self.p.step / 0.3)

        r.lateral_offset, r.heading_error, r.curvature = self.lane_geometry(r.centre)
        return r

    def lane_geometry(self, c):
        """Cross-track offset (m), heading (rad) and curvature (1/m) of the lane at the robot.

        The nearest curvature_length of the centre path is modelled as a circle (or a straight
        line when the curvature is small) and continued back to the robot. The offset is the
        signed distance from the robot to that curve (> 0: the centre is to the left), and the
        heading is the direction of the curve at its point closest to the robot. A plain
        straight-line extrapolation overestimates the offset in the AutoRace curves, and a
        polynomial y(x) fails where the lane turns sideways.
        """
        near = c[:max(3, int(self.p.curvature_length / self.p.step))]
        curvature = circle_curvature(near)
        if not np.isfinite(curvature) or abs(curvature) < self.p.straight_curvature:
            line = near[:max(2, int(self.p.fit_length / self.p.step))]
            mean = line.mean(axis=0)
            direction = np.linalg.svd(line - mean)[2][0] if len(line) >= 2 else np.array([1, 0.])
            if np.dot(direction, near[-1] - near[0]) < 0:
                direction = -direction
            closest = mean - np.dot(mean, direction) * direction    # foot of the robot origin
            tangent = direction
            curvature = 0.0 if np.isfinite(curvature) else float('nan')
        else:
            centre, radius = circle_fit(near)
            radial = -centre / (np.linalg.norm(centre) + 1e-12)     # centre -> robot direction
            closest = centre + radius * radial
            # left bend: the path goes counter-clockwise around the centre
            tangent = np.array([-radial[1], radial[0]]) * np.sign(curvature)
        left_normal = np.array([-tangent[1], tangent[0]])
        offset = float(np.dot(closest, left_normal))
        heading = float(np.arctan2(tangent[1], tangent[0]))
        return offset, heading, float(curvature)

    # drawing
    def draw(self, top_bgr, r):
        out = top_bgr.copy()

        def polyline(path, colour, thickness=1):
            if path is None or len(path) < 2:
                return
            rows, cols = self.bev.to_pixel(path[:, 0], path[:, 1])
            pts = np.stack([cols, rows], axis=1).round().astype(np.int32)
            cv2.polylines(out, [pts], False, colour, thickness, cv2.LINE_AA)

        polyline(r.yellow, (255, 0, 255))
        polyline(r.white, (255, 128, 0))
        polyline(r.centre, (0, 255, 0), 2)
        rows, cols = out.shape[:2]
        cv2.line(out, (cols // 2, rows - 1), (cols // 2, rows - 8), (0, 0, 255), 1)
        return out
