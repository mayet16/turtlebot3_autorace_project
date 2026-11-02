"""T08.2: traffic light detection by rules (NumPy + OpenCV, no ROS, no learning).

The AutoRace light is a black housing (0.12 x 0.25 m) with three lamps one above the other;
only the lit lamp is coloured (an ellipse 0.093 x 0.062 m). A lamp is accepted when:
  colour   a blob of saturated red, yellow or green, filled like an ellipse (>= 60 % of its box),
           about 1.5 x wider than tall seen from the front (narrower when seen from the side),
           with no white inside (a STOP plate has white letters)
  housing  a strip just above or below the lamp is dark (the housing with the other lamps),
           while beside the housing it is not dark (background). This rejects a yellow lane
           dash on the black floor (dark all around) and the red sign plates (no dark housing).
           The light stands on the black floor, so its dark region joins the floor: only local
           strips are checked, not connected regions.
The nearest accepted lamp is returned. Distance = fy * lamp height / box height.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np

LAMP_W, LAMP_H = 0.093, 0.0625      # m, lamp ellipse of the ROBOTIS light (texture)
HUES = {'red': ((0, 10), (170, 180)), 'yellow': ((18, 38),), 'green': ((45, 90),)}


@dataclass
class LightParams:
    roi_top: float = 0.0
    roi_bottom: float = 0.75      # lamps can be a bit below the horizon when close
    s_min: int = 100
    v_min: int = 80
    min_width: int = 4            # px
    min_height: int = 3
    aspect: tuple = (0.5, 2.6)    # lamp width / height
    min_fill: float = 0.6
    dark_v: int = 70              # housing: value below this
    strip: float = 1.5            # lamp heights of housing checked above / below the lamp
    housing_dark: float = 0.7     # dark fraction of that strip
    flank_dark: float = 0.4       # dark fraction allowed beside the housing (background)
    max_white: float = 0.05       # white inside the lamp box (a STOP plate has white letters)


@dataclass
class Light:
    colour: str
    box: tuple                    # x, y, w, h (px)
    distance: float = 0.0
    bearing: float = 0.0


def lamp_masks(hsv, p):
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    sat = (s >= p.s_min) & (v >= p.v_min)
    out = {}
    for colour, ranges in HUES.items():
        m = np.zeros(h.shape, bool)
        for lo, hi in ranges:
            m |= (h >= lo) & (h <= hi)
        out[colour] = (m & sat).astype(np.uint8)
    return out


def _dark_fraction(dark, x0, x1, y0, y1):
    rows, cols = dark.shape
    x0, x1 = max(0, int(x0)), min(cols, int(x1))
    y0, y1 = max(0, int(y0)), min(rows, int(y1))
    if x1 <= x0 or y1 <= y0:
        return None
    return float(dark[y0:y1, x0:x1].mean())


def housing(dark, x, y, w, h, p):
    """Return True if the lamp at box (x, y, w, h) sits in a dark housing on a light background.

    housing  a lamp-wide strip directly above or below the lamp is dark (the other lamps)
    flanks   beside the housing, at the lamp's rows or at the rows of that dark strip, it is not
             dark (sky, walls): a lane dash on the black floor has dark all around and is
             rejected (the bottom lamp can have the floor behind it, the housing above not)
    The housing is 1.29 lamp widths wide, so the flanks start 0.35 lamp widths beside the lamp.
    """
    bands = [(y, y + h)]                              # rows where the flanks are checked
    for y0, y1 in ((y - p.strip * h, y - 0.1 * h), (y + 1.1 * h, y + (1 + p.strip) * h)):
        f = _dark_fraction(dark, x + 0.2 * w, x + 0.8 * w, y0, y1)
        if f is not None and f >= p.housing_dark:
            bands.append((y0, y1))
    if len(bands) == 1:
        return False                                   # no dark housing above or below
    for y0, y1 in bands:                               # the bottom lamp may have floor behind
        flanks = [f for f in (_dark_fraction(dark, x - 0.75 * w, x - 0.35 * w, y0, y1),
                              _dark_fraction(dark, x + 1.35 * w, x + 1.75 * w, y0, y1))
                  if f is not None]
        if flanks and max(flanks) <= p.flank_dark:
            return True
    return False


def detect_light(image, K=None, params=None):
    """Return the nearest traffic light lamp (Light) in a BGR image, or None."""
    p = params or LightParams()
    rows = image.shape[0]
    y0, y1 = int(p.roi_top * rows), int(p.roi_bottom * rows)
    hsv = cv2.cvtColor(image[y0:y1], cv2.COLOR_BGR2HSV)
    dark = hsv[:, :, 2] < p.dark_v
    white = (hsv[:, :, 1] < 80) & (hsv[:, :, 2] > 150)
    found = []
    for colour, mask in lamp_masks(hsv, p).items():
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if w < p.min_width or h < p.min_height:
                continue
            if not p.aspect[0] <= w / h <= p.aspect[1] or area < p.min_fill * w * h:
                continue
            if white[y:y + h, x:x + w].mean() > p.max_white:
                continue
            # the lamp itself must not be part of the dark housing test region
            if not housing(dark & (labels != i), x, y, w, h, p):
                continue
            found.append(Light(colour, (int(x), int(y + y0), int(w), int(h))))
    if not found:
        return None
    light = max(found, key=lambda f: f.box[3])          # the biggest lamp = the nearest
    if K is not None:
        x, y, w, h = light.box
        light.distance = float(K[1][1] * LAMP_H / max(h, 1))
        light.bearing = float(math.atan2(K[0][2] - (x + w / 2), K[0][0]))
    return light


def draw_light(image, light):
    """Draw the lamp box and colour on the image (in place)."""
    if light is None:
        return image
    x, y, w, h = light.box
    colours = {'red': (0, 0, 255), 'yellow': (0, 255, 255), 'green': (0, 255, 0)}
    cv2.rectangle(image, (x - 2, y - 2), (x + w + 2, y + h + 2), colours[light.colour], 1)
    cv2.putText(image, f'light {light.colour} {light.distance:.2f}m', (x, max(10, y - 4)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.35, colours[light.colour], 1, cv2.LINE_AA)
    return image
