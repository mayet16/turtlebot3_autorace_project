"""T08.1: traffic sign detection (NumPy + OpenCV, no ROS).

Three methods, compared in the sign benchmark. All but sift share the candidate step:

  1. Candidates: the AutoRace signs are strongly coloured (red, blue, yellow). Pixels with high
     saturation and value in those hue ranges, in the image part where signs can be (above the
     horizon for a level camera), are joined by a small closing; every outer contour with a
     plausible size and aspect is one candidate plate (holes such as the white letters of STOP
     are inside the contour).
  2. Classification (no learning: Part I uses only hand-written algorithms)
     rules (default) colour group, plate shape and symbol layout (sign_rules.py)
     template       the box and every template are resized to patch x patch px and compared
                    by normalised cross-correlation per colour channel, inside the plate
                    shape; the best wins if score >= min_score and beats the second by margin
  Works down to plates of ~10 px, which SIFT cannot match (too few keypoints).

sift (the ROBOTIS AutoRace method, for comparison)
  SIFT keypoints of the image region and of each template, Lowe ratio test, then a RANSAC
  homography; a sign is found if at least `min_matches` matches are inliers.

Distance and bearing come from the plate height and the camera intrinsics:
  distance ~ fy * plate_height_m / plate_height_px, bearing = atan((cx - u) / fx).
"""
from dataclasses import dataclass
import math
import os

from autorace_missions.sign_rules import RuleClassifier
import cv2
import numpy as np
import yaml

# hue ranges (OpenCV 0..180) of the sign colours
HUES = {'red': ((0, 10), (170, 180)), 'yellow': ((15, 35),), 'blue': ((95, 130),)}


@dataclass
class SignParams:
    method: str = 'rules'        # 'rules', 'template' or 'sift'
    roi_top: float = 0.0         # rows [roi_top, roi_bottom) x height are searched
    roi_bottom: float = 0.55
    s_min: int = 90              # HSV saturation / value of the sign colours
    v_min: int = 50
    close_px: int = 3            # closing kernel joining the parts of a plate
    min_size: int = 8            # px, smallest plate width and height
    max_size: float = 0.6        # largest plate, fraction of the image height
    max_aspect: float = 2.6      # width / height (and inverse): a plate seen 65 deg aside is
    #                              2.4 x taller than wide; signs seen edge-on are thinner
    border: int = 1              # px, boxes touching the image border are dropped (cut signs)
    patch: int = 24              # px, comparison patch
    min_score: float = 0.55      # correlation of the best template
    margin: float = 0.05         # best - second best
    ratio: float = 0.75          # sift: Lowe ratio
    min_matches: int = 8         # sift: RANSAC inliers


@dataclass
class Detection:
    name: str
    score: float
    box: tuple                   # x, y, w, h (px)
    distance: float = 0.0
    bearing: float = 0.0


def load_templates(folder):
    """{name: (BGR image, plate mask)} and {name: plate size dict} from a templates folder.

    Without <name>.mask.png the whole image is the plate.
    """
    with open(os.path.join(folder, 'templates.yaml')) as f:
        sizes = yaml.safe_load(f)['signs']
    templates = {}
    for name in sizes:
        image = cv2.imread(os.path.join(folder, name + '.png'))
        mask_file = os.path.join(folder, name + '.mask.png')
        mask = cv2.imread(mask_file, cv2.IMREAD_GRAYSCALE) if os.path.exists(mask_file) \
            else np.full(image.shape[:2], 255, np.uint8)
        templates[name] = (image, mask)
    return templates, sizes


def colour_mask(hsv, p):
    """Pixels with a sign colour (saturated red, yellow or blue)."""
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    hue = np.zeros(h.shape, bool)
    for ranges in HUES.values():
        for lo, hi in ranges:
            hue |= (h >= lo) & (h <= hi)
    return (hue & (s >= p.s_min) & (v >= p.v_min)).astype(np.uint8) * 255


def candidates(image, p):
    """Bounding boxes (x, y, w, h) of the coloured blobs that could be sign plates."""
    rows, cols = image.shape[:2]
    y0, y1 = int(p.roi_top * rows), int(p.roi_bottom * rows)
    mask = colour_mask(cv2.cvtColor(image[y0:y1], cv2.COLOR_BGR2HSV), p)
    if p.close_px > 1:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (p.close_px, p.close_px))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    boxes = []
    for c in contours:
        x, y, w, h = cv2.boundingRect(c)
        if min(w, h) < p.min_size or max(w, h) > p.max_size * rows:
            continue
        if max(w / h, h / w) > p.max_aspect:
            continue
        if p.border >= 0 and (x <= p.border or x + w >= cols - p.border
                              or y + y0 <= p.border):
            continue
        boxes.append((x, y + y0, w, h))
    return boxes


def _resize(image, size):
    return cv2.resize(image, (size, size), interpolation=cv2.INTER_AREA).astype(np.float32)


def masked_ncc(patch, template, weight):
    """Normalised cross-correlation per colour channel inside the plate, averaged."""
    w = weight[:, :, None]
    a = patch - (patch * w).sum(axis=(0, 1)) / w.sum()
    b = template - (template * w).sum(axis=(0, 1)) / w.sum()
    num = (a * b * w).sum(axis=(0, 1))
    den = np.sqrt((a * a * w).sum(axis=(0, 1)) * (b * b * w).sum(axis=(0, 1)))
    return float(np.mean(num / np.maximum(den, 1e-6)))


class SignDetector:

    def __init__(self, templates, sizes, params=None):
        self.p = params or SignParams()
        self.rules = RuleClassifier(templates)
        self.templates = templates
        self.sizes = sizes
        self.patches = {n: (_resize(t, self.p.patch), _resize(m, self.p.patch) / 255.0)
                        for n, (t, m) in templates.items()}
        self._sift = None

    def classify(self, crop):
        """Return (name, score, second score) of the best matching template."""
        patch = _resize(crop, self.p.patch)
        scores = sorted(((masked_ncc(patch, t, m), n) for n, (t, m) in self.patches.items()),
                        reverse=True)
        return scores[0][1], scores[0][0], scores[1][0] if len(scores) > 1 else -1.0

    def detect(self, image, K=None):
        """Return the list of Detection in a BGR image (K: 3x3 intrinsics for distance)."""
        if self.p.method == 'sift':
            found = self._detect_sift(image)
        elif self.p.method == 'rules':
            found = []
            for x, y, w, h in candidates(image, self.p):
                result = self.rules.classify(image[y:y + h, x:x + w])
                if result is not None:
                    found.append(Detection(result[0], result[1], (x, y, w, h)))
        else:
            found = []
            for x, y, w, h in candidates(image, self.p):
                name, score, second = self.classify(image[y:y + h, x:x + w])
                if score >= self.p.min_score and score - second >= self.p.margin:
                    found.append(Detection(name, score, (x, y, w, h)))
        if K is not None:
            for d in found:
                x, y, w, h = d.box
                d.distance = float(K[1][1] * self.sizes[d.name]['height_m'] / max(h, 1))
                d.bearing = float(math.atan2(K[0][2] - (x + w / 2), K[0][0]))
        return self._best_per_box(found)

    @staticmethod
    def _best_per_box(found):
        """Keep the best detection where boxes overlap (one sign, one name)."""
        found = sorted(found, key=lambda d: -d.score)
        kept = []
        for d in found:
            x, y, w, h = d.box
            if all(_overlap(d.box, k.box) < 0.3 for k in kept):
                kept.append(d)
        return kept

    # ------------------------------------------------------------------ SIFT (comparison)

    def _sift_setup(self):
        self._sift = cv2.SIFT_create()
        self._matcher = cv2.BFMatcher()
        self._sift_templates = {}
        for name, (t, _) in self.templates.items():
            t = cv2.resize(t, (120, int(120 * t.shape[0] / t.shape[1])))
            kp, des = self._sift.detectAndCompute(cv2.cvtColor(t, cv2.COLOR_BGR2GRAY), None)
            self._sift_templates[name] = (kp, des, t.shape)

    def _detect_sift(self, image):
        if self._sift is None:
            self._sift_setup()
        rows = image.shape[0]
        y0, y1 = int(self.p.roi_top * rows), int(self.p.roi_bottom * rows)
        gray = cv2.cvtColor(image[y0:y1], cv2.COLOR_BGR2GRAY)
        kp, des = self._sift.detectAndCompute(gray, None)
        found = []
        if des is None or len(kp) < 2:
            return found
        for name, (tkp, tdes, shape) in self._sift_templates.items():
            if tdes is None or len(tkp) < 2:
                continue
            good = [m for m, n in (pair for pair in self._matcher.knnMatch(tdes, des, k=2)
                                   if len(pair) == 2) if m.distance < self.p.ratio * n.distance]
            if len(good) < self.p.min_matches:
                continue
            src = np.float32([tkp[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
            dst = np.float32([kp[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
            H, inliers = cv2.findHomography(src, dst, cv2.RANSAC, 5.0)
            if H is None or int(inliers.sum()) < self.p.min_matches:
                continue
            h, w = shape[:2]
            corners = cv2.perspectiveTransform(
                np.float32([[0, 0], [w, 0], [w, h], [0, h]]).reshape(-1, 1, 2), H)
            x, y, bw, bh = cv2.boundingRect(corners)
            if bw < 4 or bh < 4 or bw > image.shape[1] or bh > rows:
                continue
            found.append(Detection(name, min(1.0, int(inliers.sum()) / len(tkp)),
                                   (x, y + y0, bw, bh)))
        return found


def _overlap(a, b):
    """Intersection over the smaller box."""
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0, min(ay + ah, by + bh) - max(ay, by))
    return ix * iy / max(1, min(aw * ah, bw * bh))


def draw(image, detections):
    """Return a copy of the image with the detections drawn."""
    out = image.copy()
    for d in detections:
        x, y, w, h = d.box
        cv2.rectangle(out, (x, y), (x + w, y + h), (0, 255, 0), 1)
        label = f'{d.name} {d.score:.2f}' + (f' {d.distance:.2f}m' if d.distance else '')
        cv2.putText(out, label, (x, max(10, y - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                    (0, 255, 0), 1, cv2.LINE_AA)
    return out
