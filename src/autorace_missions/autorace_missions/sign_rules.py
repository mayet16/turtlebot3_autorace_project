"""T08.1: rule-based sign classification (hand-written rules, no learning).

Part I uses only algorithms (no trained models), so a candidate plate is named by rules on
its colours, its shape and the layout of its symbol. All measures are taken inside the
plate: the convex hull of the plate colour, so the background (sky, walls) does not count.

  colour group (fractions of the candidate box)
    triangle  yellow inside a red border        -> construction / intersection / tunnel
    blue      mostly blue                       -> parking / left / right
    red       mostly red, no yellow             -> stop / noentry
  blue
    shape     hull fill = hull area / box area: ~1.0 square (parking), ~0.79 circle (arrows)
    arrow     the white arrow's stem is in the lower half: on the right for the left arrow
              (the arrow turns left), on the left for the right arrow
  red
    no entry  one white horizontal bar across the middle: the middle band is white over most
              of the width, the top band is not
    stop      white letters, not a continuous bar
    (a lamp of the traffic light has no white inside: rejected)
  triangle
    symbol    the dark symbol inside the triangle is compared with the dark symbols of the
              three triangle templates (correlation of the dark masks); the best wins

Each rule also checks that the measures are plausible; anything else is rejected (None).
A plate is never much wider than tall (turning a sign only narrows it). A triangle seen from
far aside is not read: its symbol is unreadable, and such a sign is not for our lane.
Thresholds were set by hand from the measures on the templates and on the sim tuning images.
"""
from dataclasses import dataclass

import cv2
import numpy as np

TRIANGLES = ('construction', 'intersection', 'tunnel')


@dataclass
class RuleParams:
    s_min: int = 90               # saturated colour (HSV)
    v_min: int = 50
    white_s: int = 80             # white: low saturation ...
    white_v: float = 0.6          # ... and value above this fraction of the plate's bright value
    dark_v: float = 0.45          # dark: value below this fraction
    group_min: float = 0.35       # blue / red group: fraction of the box
    triangle_yellow: float = 0.10
    triangle_red: float = 0.12
    square_fill: float = 0.90     # hull fill above: square (parking)
    circle_fill: float = (0.62, 0.90)
    arrow_side: float = 0.05      # stem centre at least this far from the middle (0..1)
    white_min: float = 0.06       # white inside the plate (symbol) ...
    white_max: float = 0.55
    bar_continuity: float = 0.75  # no entry: middle band white over this part of the width
    symbol_min: float = 0.25      # triangle: correlation of the dark symbol
    max_wide: float = 1.35        # plate width / height: turning a sign only narrows it
    max_tall: float = 1.7         # triangle height / width (seen more than ~55 deg aside)
    patch: int = 24


def colour_masks(crop, p):
    """Masks red, blue, yellow, white, dark of a BGR crop (white/dark relative to the crop)."""
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV).astype(np.int32)
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    vref = max(float(np.percentile(v, 95)), 1.0)
    sat = (s >= p.s_min) & (v >= p.v_min)
    return {
        'red': sat & ((h <= 10) | (h >= 170)),
        'blue': sat & (h >= 95) & (h <= 130),
        'yellow': sat & (h >= 15) & (h <= 35),
        'white': (s < p.white_s) & (v > p.white_v * vref),
        'dark': v < p.dark_v * vref,
    }


def plate_blob(mask):
    """Return the largest blob of a colour mask, without thin strips.

    The sign is a thin box whose narrow side face also shows the (squeezed) texture: it appears
    as a 1-3 px colour strip next to the plate. An opening removes it (only for plates big
    enough to keep their shape).
    """
    m = mask.astype(np.uint8)
    if min(m.shape) >= 16:
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
    if n <= 1:
        return None
    biggest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return labels == biggest


def hull_mask(mask):
    """Return the filled convex hull of a mask (the plate outline), or None if empty."""
    if mask is None:
        return None
    points = cv2.findNonZero(mask.astype(np.uint8))
    if points is None or len(points) < 3:
        return None
    out = np.zeros(mask.shape, np.uint8)
    cv2.fillConvexPoly(out, cv2.convexHull(points), 1)
    return out.astype(bool)


def _box(mask):
    ys, xs = np.nonzero(mask)
    return xs.min(), xs.max() + 1, ys.min(), ys.max() + 1


def _dark_symbol(crop, plate, p):
    """Darkness (inverted brightness) inside the plate, patch x patch, mean removed.

    Continuous, not a dark/not-dark mask: a small blurred symbol is grey, not black.
    Only the inner part counts (the red border is the same on all triangles).
    """
    x0, x1, y0, y1 = _box(plate)
    v = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)[y0:y1, x0:x1, 2].astype(np.float32)
    dark = cv2.resize(255.0 - v, (p.patch, p.patch), interpolation=cv2.INTER_AREA)
    inside = cv2.resize(plate[y0:y1, x0:x1].astype(np.uint8), (p.patch, p.patch)) > 0
    inner = cv2.erode(inside.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
    if inner.sum() < 10:
        inner = inside
    dark = dark - dark[inner].mean()
    dark[~inner] = 0.0
    return dark


class RuleClassifier:

    def __init__(self, templates, params=None):
        """templates: {name: (BGR, mask)}; only the triangle symbols are used."""
        self.p = params or RuleParams()
        self.symbols = {}
        for name in TRIANGLES:
            if name in templates:
                image, mask = templates[name]
                self.symbols[name] = _dark_symbol(image, mask > 0, self.p)

    def classify(self, crop):
        """Return (name, score) of a candidate plate, or None if it is not a sign."""
        p = self.p
        if min(crop.shape[:2]) < 4:
            return None
        m = colour_masks(crop, p)
        frac = {k: float(v.mean()) for k, v in m.items()}
        if frac['yellow'] >= p.triangle_yellow and frac['red'] >= p.triangle_red:
            return self._triangle(crop, m)
        if frac['blue'] >= p.group_min and frac['blue'] > frac['red']:
            return self._blue(m)
        if frac['red'] >= p.group_min and frac['yellow'] < 0.05:
            return self._red(m)
        return None

    def _plausible(self, width, height, max_tall=99.0):
        return width <= self.p.max_wide * height and height <= max_tall * width

    def _inside(self, m, colour):
        """Plate (hull of its colour), how much of its box it fills, white inside it."""
        plate = hull_mask(plate_blob(m[colour]))
        if plate is None:
            return None, 0.0, 0.0
        x0, x1, y0, y1 = _box(plate)
        if not self._plausible(x1 - x0, y1 - y0):
            return None, 0.0, 0.0
        fill = plate.sum() / max(1, (x1 - x0) * (y1 - y0))
        white = float((m['white'] & plate).sum() / max(1, plate.sum()))
        return plate, fill, white

    def _blue(self, m):
        p = self.p
        plate, fill, white = self._inside(m, 'blue')
        if plate is None or not p.white_min <= white <= p.white_max:
            return None
        if fill >= p.square_fill:
            return 'parking', float(min(1.0, (fill - 0.8) / 0.2))
        if not p.circle_fill[0] <= fill <= p.circle_fill[1]:
            return None
        x0, x1, y0, y1 = _box(plate)
        lower = (m['white'] & plate)[y0 + int(0.55 * (y1 - y0)):y0 + int(0.92 * (y1 - y0)),
                                     x0:x1]
        xs = np.nonzero(lower)[1]
        if len(xs) == 0:
            return None
        side = xs.mean() / max(1, x1 - x0) - 0.5      # > 0: stem on the right
        if abs(side) < p.arrow_side:
            return None
        return ('left' if side > 0 else 'right'), float(min(1.0, abs(side) / 0.15))

    def _red(self, m):
        p = self.p
        plate, fill, white = self._inside(m, 'red')
        if plate is None or not p.white_min <= white <= p.white_max:
            return None                                   # e.g. a red lamp: no white inside
        x0, x1, y0, y1 = _box(plate)
        w = (m['white'] & plate)[y0:y1, x0:x1]
        h, wd = w.shape
        band = w[int(0.42 * h):max(int(0.58 * h), int(0.42 * h) + 1),
                 int(0.2 * wd):max(int(0.8 * wd), int(0.2 * wd) + 1)]
        continuity = float((band.mean(axis=0) >= 0.5).mean())
        top = float(w[int(0.1 * h):max(int(0.3 * h), int(0.1 * h) + 1)].mean())
        if continuity >= p.bar_continuity and top < 0.2:
            return 'noentry', continuity
        return 'stop', float(1.0 - continuity)

    def _triangle(self, crop, m):
        p = self.p
        plate = hull_mask(plate_blob(m['red'] | m['yellow']))
        if plate is None or not self.symbols:
            return None
        x0, x1, y0, y1 = _box(plate)
        if not self._plausible(x1 - x0, y1 - y0, p.max_tall):
            return None
        fill = plate.sum() / max(1, (x1 - x0) * (y1 - y0))
        if not 0.35 <= fill <= 0.75:                      # a triangle fills about half its box
            return None
        symbol = _dark_symbol(crop, plate, p)
        scores = {}
        for name, ref in self.symbols.items():
            den = np.linalg.norm(symbol) * np.linalg.norm(ref)
            scores[name] = float((symbol * ref).sum() / den) if den > 0 else 0.0
        name = max(scores, key=scores.get)
        if scores[name] < p.symbol_min:
            return None
        return name, scores[name]
