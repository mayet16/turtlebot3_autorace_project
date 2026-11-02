"""T08.6: level crossing bar detection by rules (NumPy + OpenCV, no ROS, no learning).

The AutoRace bar is a box of 0.30 x 0.02 x 0.05 m with red and white stripes. Down, it lies
across the road 0.125 m above the floor; up, it stands vertically beside the road. In the
camera image it is a row (down) or a column (up) of red stripes of the same size, with white
ones between them. A bar is accepted when:
  stripes  at least min_stripes red blobs, filled like rectangles, of similar size, lined up
           along one axis (down: same rows, side by side; up: same columns, one above the
           other), the gaps between them shorter than max_gap stripe lengths
  shape    the box around them is long: length >= min_aspect x thickness
A STOP or no-entry plate or a red lamp is one red blob, so it is never a bar.
Distance = fy * size / box size (down: the bar is 0.05 m tall; up: its length 0.30 m is used,
only when the pole is at least a stripe away from the image border: else part of it may be out
of the image, and the distance is unknown, 0).
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np

BAR_LENGTH, BAR_THICKNESS = 0.30, 0.05      # m (ROBOTIS traffic_bar model)


@dataclass
class BarParams:
    s_min: int = 100              # red: saturation and value above
    v_min: int = 60
    min_size: int = 3             # px, smallest stripe side
    min_fill: float = 0.7         # stripe area / box area
    min_stripes: int = 2
    size_ratio: float = 1.6       # stripes across the bar differ at most this much
    max_gap: float = 2.5          # gaps between stripes, in stripe lengths along the bar
    min_aspect: float = 2.0       # bar box length / thickness (2 red stripes + the white one
    #                               between: ~2.4 for the pole seen from 0.3 m)


@dataclass
class Bar:
    state: str                    # 'down' or 'up'
    box: tuple                    # x, y, w, h (px)
    stripes: int
    stripe: float = 0.0           # px, mean length of a red stripe along the bar
    distance: float = 0.0         # m from the camera (0: unknown)
    bearing: float = 0.0          # rad, > 0 = to the left of the camera axis


def red_stripes(image, p):
    """Return the boxes (x, y, w, h) of the rectangle-like red blobs."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    mask = (((h <= 10) | (h >= 170)) & (s >= p.s_min) & (v >= p.v_min)).astype(np.uint8)
    n, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    return [tuple(int(q) for q in stats[i][:4]) for i in range(1, n)
            if min(stats[i][2], stats[i][3]) >= p.min_size and
            stats[i][4] >= p.min_fill * stats[i][2] * stats[i][3]]


def chains(boxes, axis, p):
    """Group stripes lined up along axis (0: x, side by side; 1: y, stacked)."""
    across = 1 - axis
    out = []
    for b in sorted(boxes, key=lambda b: b[axis]):
        for chain in out:
            last = chain[-1]
            size_last, size_b = last[2 + across], b[2 + across]
            centre_last = last[across] + size_last / 2
            centre_b = b[across] + size_b / 2
            gap = b[axis] - (last[axis] + last[2 + axis])
            if (max(size_last, size_b) <= p.size_ratio * min(size_last, size_b) and
                    abs(centre_b - centre_last) <= 0.5 * max(size_last, size_b) and
                    -2 <= gap <= p.max_gap * max(last[2 + axis], b[2 + axis])):
                chain.append(b)
                break
        else:
            out.append([b])
    return out


def detect_bar(image, K=None, params=None):
    """Return the nearest level crossing bar (Bar) in a BGR image, or None."""
    p = params or BarParams()
    stripes = red_stripes(image, p)
    found = []
    for axis, state in ((0, 'down'), (1, 'up')):
        for chain in chains(stripes, axis, p):
            if len(chain) < p.min_stripes:
                continue
            x0 = min(b[0] for b in chain)
            y0 = min(b[1] for b in chain)
            x1 = max(b[0] + b[2] for b in chain)
            y1 = max(b[1] + b[3] for b in chain)
            length, thickness = (x1 - x0, y1 - y0) if axis == 0 else (y1 - y0, x1 - x0)
            if length < p.min_aspect * thickness:
                continue
            stripe = float(np.mean([b[2 + axis] for b in chain]))
            found.append(Bar(state, (x0, y0, x1 - x0, y1 - y0), len(chain), stripe))
    if not found:
        return None
    bar = max(found, key=lambda b: b.box[2] * b.box[3])       # the biggest = the nearest
    if K is not None:
        x, y, w, h = bar.box
        rows = image.shape[0]
        if bar.state == 'down':
            bar.distance = float(K[1][1] * BAR_THICKNESS / max(h, 1))
        elif y > bar.stripe and y + h < rows - bar.stripe:     # the whole pole in view
            bar.distance = float(K[1][1] * BAR_LENGTH / max(h, 1))
        bar.bearing = float(math.atan2(K[0][2] - (x + w / 2), K[0][0]))
    return bar


def draw_bar(image, bar):
    """Draw the bar box and state on the image (in place)."""
    if bar is None:
        return image
    x, y, w, h = bar.box
    cv2.rectangle(image, (x - 2, y - 2), (x + w + 2, y + h + 2), (255, 0, 255), 1)
    cv2.putText(image, f'bar {bar.state} {bar.distance:.2f}m', (x, max(10, y - 4)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 255), 1, cv2.LINE_AA)
    return image
