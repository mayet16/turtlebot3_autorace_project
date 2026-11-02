"""Offline lane detection benchmark on saved sim images (lane optimisation).

  python3 tools/lane_offline.py <raw folder> [name=value ...] [--debug out_folder]
                                [--perturb gain|gamma|warm|blur|noise|shade <amount>]

The raw folder is written by `lane_benchmark -p save_raw:=true` (<label>_raw/: NNN.png +
camera.json); the poses are read from the benchmark CSV next to it (<label>.csv, same order).
Each image goes through the bird's-eye view and LaneDetector with the given LaneParams
overrides (e.g. agree=0.05 prefer_line=yellow), and is scored against the track truth like
the online benchmark. The detector runs 3 times per image (it uses the previous frame), as
after a teleport. Seconds instead of a 4-minute sim run: for tuning; confirm in the sim.
"""
import csv
import json
import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
from autorace_lane.benchmark_node import score, summarise
from autorace_lane.birdseye import BirdsEye, quaternion_matrix, View
from autorace_lane.camera_models import Pinhole
from autorace_lane.detection import LaneDetector, LaneParams
from autorace_lane.track_truth import TrackTruth
import cv2
import numpy as np


def parse(value, default):
    if isinstance(default, tuple):
        return tuple(type(default[0])(v) for v in value.split(','))
    if isinstance(default, bool):
        return value.lower() in ('1', 'true', 'yes')
    return type(default)(value)


def perturb(image, kind, amount):
    """Lighting / camera changes the real robot will see (applied to the camera image)."""
    img = image.astype(np.float32)
    if kind == 'gain':                        # darker (< 1) or brighter (> 1)
        img *= amount
    elif kind == 'gamma':
        img = 255 * (img / 255) ** amount
    elif kind == 'warm':                      # colour cast: more red, less blue (BGR)
        img *= np.array([1 - amount, 1.0, 1 + amount])
    elif kind == 'blur':
        img = cv2.GaussianBlur(img, (0, 0), amount)
    elif kind == 'noise':
        img += np.random.default_rng(0).normal(0, amount, img.shape)
    elif kind == 'shade':                     # dark band across the image (shadow)
        rows = img.shape[0]
        img[int(0.55 * rows):int(0.75 * rows)] *= amount
    return np.clip(img, 0, 255).astype(np.uint8)


def run(folder, overrides, debug=None, change=None):
    defaults = LaneParams()
    params = LaneParams(**{**defaults.__dict__, **{
        k: parse(v, getattr(defaults, k)) for k, v in overrides.items()}})
    with open(os.path.join(folder, 'camera.json')) as f:
        c = json.load(f)
    bev = BirdsEye(Pinhole(c['k'], c['d'], c['width'], c['height']),
                   quaternion_matrix(*c['quaternion']), c['translation'], View())
    detector = LaneDetector(bev, params)
    texture = os.path.join(get_package_share_directory('autorace_sim'), 'models',
                           'turtlebot3_autorace_2020', 'course', 'materials', 'textures',
                           'course.png')
    truth = TrackTruth(texture)
    with open(folder.rstrip('/')[:-len('_raw')] + '.csv') as f:
        poses = [(float(r['x']), float(r['y']), float(r['yaw'])) for r in csv.DictReader(f)]
    rows = []
    for index, (x, y, yaw) in enumerate(poses, 1):
        image = cv2.imread(os.path.join(folder, f'{index:03d}.png'))
        true_lane = truth.lane_at(x, y, yaw)
        if image is None or true_lane is None:
            continue
        if change:
            image = perturb(image, *change)
        top = bev.warp(image)
        for _ in range(3):
            r = detector.detect(top)
        row = score(truth, x, y, yaw, true_lane, r)
        row['index'] = index
        rows.append(row)
        if debug:
            os.makedirs(debug, exist_ok=True)
            out = detector.draw(top, r)
            true = truth.top_view_masks(bev, x, y, yaw)     # true lines: thin dark outlines
            for name, colour in (('yellow', (0, 120, 255)), ('white', (0, 0, 255))):
                edge = cv2.morphologyEx(true[name].astype(np.uint8), cv2.MORPH_GRADIENT,
                                        np.ones((3, 3), np.uint8)) > 0
                out[edge] = colour
            text = f"{index} path {100 * row['centre_error']:.1f} cm " \
                   f"{row['direction_error_deg']:.0f} deg {row['status']}"
            cv2.putText(out, text, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 200, 255), 1)
            cv2.imwrite(os.path.join(debug, f'{index:03d}.png'), out)
    return rows


if __name__ == '__main__':
    args = sys.argv[1:]
    debug = None
    if '--debug' in args:
        i = args.index('--debug')
        debug = args[i + 1]
        del args[i:i + 2]
    change = None
    if '--perturb' in args:                   # --perturb gain 0.5
        i = args.index('--perturb')
        change = (args[i + 1], float(args[i + 2]))
        del args[i:i + 3]
    folder = args[0]
    rows = run(folder, dict(a.split('=', 1) for a in args[1:]), debug, change)
    s = summarise(rows)
    print(f"n {s['poses']}  found {s['lane_found_pct']:.0f}%  within 5cm/15deg "
          f"{s['within_5cm_15deg_pct']:.0f}%  wrong lane {s['wrong_lane_pct']:.0f}%  median "
          f"{s['centre_error_median_cm']:.2f} cm {s['direction_error_median_deg']:.1f} deg")
    bad = [r for r in rows if math.isnan(r['centre_error']) or r['centre_error'] > 0.05
           or r['direction_error_deg'] > 15]
    print('not within:', ' '.join(
        f"{r['index']}({'none' if math.isnan(r['centre_error']) else round(100 * r['centre_error'])})"
        for r in bad))
