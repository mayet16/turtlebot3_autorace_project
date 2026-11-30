"""P2.2 baseline: score the Part I classic colour masks on the labelled AutoRace images.

Usage: ros2 run autorace_dl baseline_classic [dataset folder] [out folder]
  dataset: ~/autorace_ws/datasets/autorace_seg (full 800x600 pairs, see docs/DATASET.md)
  out:     ~/autorace_ws/results/part2_baseline (not in git)

The Part I detector as it drove (lane.yaml + real.yaml, LaneDetector.masks()) on each image:
camera image -> bird's-eye view (our 800x600 calibration, our mount from real.yaml) -> white and
yellow masks in the top view -> back to camera pixels with the same geometry (every camera pixel
on the floor looks up its top-view cell), so the classic masks lie on the labels exactly like the
DL output will. The filter sizes (10 cm background, 4.5 cm line width) assume our mount; the
dataset robots may be mounted a little differently.

Scored (metrics.py) in two regions of the camera image, both inside the ROI crop of the DL
input (bottom half, crop.json of autorace_seg_crop):
  view: the pixels the Part I bird's-eye view covers (what the lane logic uses): main comparison
  crop: the whole crop; outside the view the classic detector sees nothing (counts as missed)
Groups: split, lights on / off, track (circle / autorace), ground, inverse, bag, folder.
Outputs: summary.md, per_image.csv, examples_*.jpg (image | label | classic).
"""
import csv
from dataclasses import fields
import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from autorace_dl.metrics import add, CLASS_NAMES, counts, scores
from autorace_lane.birdseye import BirdsEye, mount_pose, View
from autorace_lane.camera_models import Pinhole
from autorace_lane.detection import LaneDetector, LaneParams
import cv2
import numpy as np
from PIL import Image
import yaml

WS = os.path.expanduser('~/autorace_ws')
CONFIG = Path(get_package_share_directory('autorace_lane')) / 'config'
CROP_TOP = 0.5           # ROI crop of the DL input (P2.1b): bottom half, full width
GROUPS = ['split', 'lights', 'track', 'ground', 'inverse', 'bag', 'folder']


def lane_params():
    """Return the LaneParams of the real robot: defaults, then lane.yaml, then real.yaml."""
    values = {}
    names = {f.name: f for f in fields(LaneParams)}
    for name in ('lane.yaml', 'real.yaml'):
        p = yaml.safe_load((CONFIG / name).read_text()).get('lane_detector', {})
        for k, v in p.get('ros__parameters', {}).items():
            if k in names:
                values[k] = tuple(v) if isinstance(names[k].default, tuple) else v
    return LaneParams(**values)


def real_pose():
    """Camera mount (rotation, translation) of the real robot from real.yaml."""
    p = yaml.safe_load((CONFIG / 'real.yaml').read_text())['/**']['ros__parameters']
    return mount_pose(p['mount_x'], p['mount_y'], p['mount_z'], p['mount_pitch'])


def load_camera(width, height):
    """Our camera calibration at the image size (tb3_camera_<w>x<h>.yaml)."""
    c = yaml.safe_load((CONFIG / 'calibration' / f'tb3_camera_{width}x{height}.yaml').read_text())
    return Pinhole(c['camera_matrix']['data'], c['distortion_coefficients']['data'],
                   c['image_width'], c['image_height'])


def camera_to_top(camera, bev, rotation, translation):
    """For every camera pixel: its top-view cell (row, col) on the floor, or -1.

    Pixel -> undistorted ray -> floor (z = 0). Rays the distortion model cannot invert (projected
    back more than 0.5 px away) are dropped.
    """
    h, w = camera.height, camera.width
    v, u = np.mgrid[0:h, 0:w]
    pix = np.stack([u.ravel(), v.ravel()], 1).astype(np.float64)
    norm = cv2.undistortPoints(pix.reshape(-1, 1, 2), camera.k, camera.d).reshape(-1, 2)
    rays = np.c_[norm, np.ones(len(norm))] @ rotation.T          # in base_footprint
    rows = np.full(len(pix), -1)
    cols = np.full(len(pix), -1)
    down = rays[:, 2] < -1e-6
    s = -translation[2] / rays[down, 2]
    floor = translation + s[:, None] * rays[down]
    back = camera.project((floor - translation) @ rotation)       # round trip check
    ok = np.isfinite(back).all(1) & (np.linalg.norm(back - pix[down], axis=1) < 0.5)
    r, c = bev.to_pixel(floor[:, 0], floor[:, 1])
    r, c = np.round(r).astype(int), np.round(c).astype(int)
    shape = bev.valid.shape
    ok &= (r >= 0) & (r < shape[0]) & (c >= 0) & (c < shape[1])
    ok[ok] &= bev.valid[r[ok], c[ok]]
    idx = np.nonzero(down)[0][ok]
    rows[idx], cols[idx] = r[ok], c[ok]
    return rows.reshape(h, w), cols.reshape(h, w)


def classic_prediction(detector, bev, lookup, image):
    """Class map (0 / 1 white / 2 yellow) of the Part I masks, in camera pixels."""
    m = detector.masks(bev.warp(image))
    rows, cols = lookup
    seen = rows >= 0
    pred = np.zeros(image.shape[:2], np.uint8)
    white = np.zeros_like(seen)
    yellow = np.zeros_like(seen)
    white[seen] = m['white'][rows[seen], cols[seen]] > 0
    yellow[seen] = m['yellow'][rows[seen], cols[seen]] > 0
    pred[white] = 1
    pred[yellow & ~white] = 2
    return pred


def tile(image, label, pred, r0, view, width=400):
    """Return image | label | classic of the cropped rows, for the example sheets.

    In the classic column the pixels outside the bird's-eye view are darkened: the detector
    does not look there.
    """
    colours = {1: (255, 0, 255), 2: (0, 255, 255)}
    out = []
    for m in (None, label, pred):
        img = image[r0:].copy()
        if m is pred:
            img[~view[r0:]] = img[~view[r0:]] // 3
        if m is not None:
            for v, col in colours.items():
                img[m[r0:] == v] = col
        out.append(cv2.resize(img, (width, width * img.shape[0] // img.shape[1])))
    return np.hstack(out)


def table(title, groups, region):
    """Markdown table of the scores of each group."""
    lines = [f'**{title}** (region `{region}`)', '',
             '| group | images | white IoU | yellow IoU | mean IoU | white Dice | yellow Dice'
             ' | mean Dice | pixel acc | white P / R | yellow P / R |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for name, (n, total) in groups.items():
        s = scores(total)
        lines.append(
            f'| {name} | {n} | {s["white_iou"]:.3f} | {s["yellow_iou"]:.3f} | {s["mean_iou"]:.3f}'
            f' | {s["white_dice"]:.3f} | {s["yellow_dice"]:.3f} | {s["mean_dice"]:.3f}'
            f' | {s["pixel_acc"]:.4f} | {s["white_prec"]:.2f} / {s["white_rec"]:.2f}'
            f' | {s["yellow_prec"]:.2f} / {s["yellow_rec"]:.2f} |')
    return lines + ['']


def evaluate(data, out):
    """Score the classic masks on every image of data, write the results to out."""
    data, out = Path(data), Path(out)
    out.mkdir(parents=True, exist_ok=True)
    index = list(csv.DictReader(open(data / 'index.csv')))
    first = cv2.imread(str(data / index[0]['split'] / 'images' / index[0]['file']))
    h, w = first.shape[:2]
    camera = load_camera(w, h)
    rotation, translation = real_pose()
    bev = BirdsEye(camera, rotation, translation, View())
    params = lane_params()
    detector = LaneDetector(bev, params)
    lookup = camera_to_top(camera, bev, rotation, translation)
    r0 = int(round(CROP_TOP * h))
    regions = {'crop': np.zeros((h, w), bool), 'view': np.zeros((h, w), bool)}
    regions['crop'][r0:] = True
    regions['view'] = regions['crop'] & (lookup[0] >= 0)

    totals = {reg: {} for reg in regions}   # region -> group name -> [images, counts]
    rows, examples = [], []
    for row in index:
        image = cv2.imread(str(data / row['split'] / 'images' / row['file']))
        label = np.array(Image.open(data / row['split'] / 'masks' / row['file']))
        pred = classic_prediction(detector, bev, lookup, image)
        rec = {k: row[k] for k in ['split', 'file', 'lights', 'track', 'ground', 'inverse', 'bag']}
        for reg, region in regions.items():
            c = counts(pred, label, region)
            s = scores(c)
            for name in CLASS_NAMES.values():
                tp, fp, fn = c[[k for k, v in CLASS_NAMES.items() if v == name][0]]
                rec[f'{reg}_{name}_iou'] = round(s[f'{name}_iou'], 4) if tp + fp + fn else ''
            keys = ['all'] + [f'{g}={row[g]}' for g in GROUPS]
            for key in keys:
                n, total = totals[reg].get(key, (0, {}))
                totals[reg][key] = (n + 1, add(total, c))
        rows.append(rec)
        examples.append((row, image, label, pred))

    with open(out / 'per_image.csv', 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    md = ['# P2.2 baseline: Part I classic masks on the labelled images', '',
          f'Images {w}x{h}, calibration tb3_camera_{w}x{h}.yaml, mount from real.yaml, '
          f'LaneParams from lane.yaml + real.yaml: {params}', '',
          f'Regions: crop = rows {r0}-{h - 1} (ROI crop of the DL input); view = the part of the '
          f'crop the bird\'s-eye view covers ({regions["view"].sum() / regions["crop"].sum():.0%} '
          'of the crop pixels).', '']
    for reg in ('view', 'crop'):
        t = totals[reg]
        split = {k: t[k] for k in ['split=test', 'split=val', 'split=train', 'all']}
        md += table('By split', split, reg)
        md += test_conditions(examples, regions[reg], reg)
        for g in GROUPS[1:]:
            sub = {k: v for k, v in sorted(t.items()) if k.startswith(g + '=')}
            md += table(f'By {g}, all {len(index)} images', sub, reg)
    (out / 'summary.md').write_text('\n'.join(md))

    # example sheets: the worst lights-off and lights-on test images (mean view IoU)
    def mean_iou(rec):
        v = [rec[f'view_{n}_iou'] for n in CLASS_NAMES.values() if rec[f'view_{n}_iou'] != '']
        return np.mean(v) if v else 1.0
    order = sorted(range(len(rows)), key=lambda k: mean_iou(rows[k]))
    for lights in ('off', 'on'):
        pick = [k for k in order if rows[k]['split'] == 'test' and rows[k]['lights'] == lights][:6]
        sheet = np.vstack([tile(*examples[k][1:], r0, regions['view']) for k in pick])
        cv2.imwrite(str(out / f'examples_test_lights_{lights}_worst.jpg'), sheet,
                    [cv2.IMWRITE_JPEG_QUALITY, 85])
    print((out / 'summary.md').read_text()[:4000])
    print('written to', out)


def test_conditions(examples, region, reg):
    """Per condition on the test split only (the split the DL model is compared on)."""
    groups = {}
    for row, image, label, pred in examples:
        if row['split'] != 'test':
            continue
        c = counts(pred, label, region)
        for key in ['all test'] + [f'{g}={row[g]}' for g in GROUPS[1:6]]:
            n, total = groups.get(key, (0, {}))
            groups[key] = (n + 1, add(total, c))
    return table('Test split by condition', dict(sorted(groups.items())), reg)


def main():
    data = sys.argv[1] if len(sys.argv) > 1 else os.path.join(WS, 'datasets', 'autorace_seg')
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(WS, 'results', 'part2_baseline')
    evaluate(data, out)


if __name__ == '__main__':
    main()
