"""P2.3b: the U-Net against the Part I classic detector on the test split (used once).

Usage (PyTorch environment, ROS sourced so that autorace_lane is found):
  PYTHONPATH=src/autorace_dl python3 -m autorace_dl.evaluate_dl <checkpoint best.pt>
      [--data datasets/autorace_seg] [--split test] [--out results/part2_eval]

Both detectors see the same full 800x600 images and are scored by metrics.py against the same
labels, in the same two regions as the baseline (baseline_classic.py):
  view: the part of the DL input crop the Part I bird's-eye view covers (what the lane logic uses)
  crop: the whole DL input crop (bottom half of the frame)
Classic: Part I masks in the bird's-eye view, mapped back to camera pixels (baseline_classic.py).
U-Net: crop the bottom half, resize to the network input, class map upsampled to the crop size
(bilinear logits, argmax) and put back into the frame (rows above the crop = background).
Groups: all, lights on / off, track, ground, inverse, bag. Also the time per frame of both
detectors on this computer (PyTorch on the CPU for the U-Net; ONNX / cv2.dnn is measured in P2.4).
Outputs: summary.md, per_image.csv, examples_lights_{off,on}.jpg (image | label | classic | U-Net).
"""
import argparse
import csv
import os
from pathlib import Path
import time

from autorace_dl.baseline_classic import (camera_to_top, classic_prediction, CROP_TOP,
                                          lane_params, load_camera, real_pose)
from autorace_dl.data import normalise
from autorace_dl.metrics import add, counts, scores
from autorace_dl.model import LaneUNet
from autorace_lane.birdseye import BirdsEye, View
from autorace_lane.detection import LaneDetector
import cv2
import numpy as np
from PIL import Image
import torch
import torch.nn.functional as F

WS = os.path.expanduser('~/autorace_ws')
CONDITIONS = ['lights', 'track', 'ground', 'inverse', 'bag']
COLOURS = {1: (255, 0, 255), 2: (0, 255, 255)}            # BGR: white_line magenta, yellow_line


def load_model(path):
    """Return (LaneUNet, input size (w, h), checkpoint) from a train.py checkpoint."""
    ck = torch.load(path, map_location='cpu', weights_only=False)
    model = LaneUNet(ck['encoder'], pretrained=False)
    model.load_state_dict(ck['model'])
    model.eval()
    return model, tuple(ck['size']), ck


def dl_prediction(model, size, image, r0):
    """Class map of the full frame from the U-Net (rows above r0 = background)."""
    crop = image[r0:]
    rgb = cv2.resize(cv2.cvtColor(crop, cv2.COLOR_BGR2RGB), size, interpolation=cv2.INTER_AREA)
    with torch.no_grad():
        logits = model(torch.from_numpy(normalise(rgb[None])))
        logits = F.interpolate(logits, size=crop.shape[:2], mode='bilinear', align_corners=False)
    pred = np.zeros(image.shape[:2], np.uint8)
    pred[r0:] = logits.argmax(dim=1)[0].numpy().astype(np.uint8)
    return pred


def side_by_side(title, groups):
    """Markdown table: classic and U-Net scores of each group, and the gain in mean IoU."""
    lines = [f'**{title}**', '',
             '| group | images | classic white IoU | classic yellow IoU | classic mean IoU'
             ' | classic mean Dice | U-Net white IoU | U-Net yellow IoU | U-Net mean IoU'
             ' | U-Net mean Dice | gain mean IoU |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for name, (n, cl, dl) in groups.items():
        c, d = scores(cl), scores(dl)
        lines.append(
            f'| {name} | {n} | {c["white_iou"]:.3f} | {c["yellow_iou"]:.3f} | {c["mean_iou"]:.3f}'
            f' | {c["mean_dice"]:.3f} | {d["white_iou"]:.3f} | {d["yellow_iou"]:.3f}'
            f' | **{d["mean_iou"]:.3f}** | {d["mean_dice"]:.3f}'
            f' | {d["mean_iou"] - c["mean_iou"]:+.3f} |')
    return lines + ['']


def detail(title, groups):
    """Markdown table: precision / recall and pixel accuracy of both detectors."""
    lines = [f'**{title}**', '',
             '| group | classic white P / R | classic yellow P / R | classic pixel acc'
             ' | U-Net white P / R | U-Net yellow P / R | U-Net pixel acc |',
             '|---|---|---|---|---|---|---|']
    for name, (n, cl, dl) in groups.items():
        c, d = scores(cl), scores(dl)
        lines.append(
            f'| {name} | {c["white_prec"]:.2f} / {c["white_rec"]:.2f}'
            f' | {c["yellow_prec"]:.2f} / {c["yellow_rec"]:.2f} | {c["pixel_acc"]:.4f}'
            f' | {d["white_prec"]:.2f} / {d["white_rec"]:.2f}'
            f' | {d["yellow_prec"]:.2f} / {d["yellow_rec"]:.2f} | {d["pixel_acc"]:.4f} |')
    return lines + ['']


def tile(image, label, classic, dl, r0, view, width=360):
    """Return image | label | classic | U-Net of the crop rows (classic: outside its view dark)."""
    out = []
    for m in (None, label, classic, dl):
        img = image[r0:].copy()
        if m is classic:
            img[~view[r0:]] = img[~view[r0:]] // 3
        if m is not None:
            for v, col in COLOURS.items():
                img[m[r0:] == v] = col
        out.append(cv2.resize(img, (width, width * img.shape[0] // img.shape[1])))
    return np.hstack(out)


def timing(fn, n=30):
    """Median time of fn() in ms (after 3 warm-up calls)."""
    for _ in range(3):
        fn()
    t = []
    for _ in range(n):
        t0 = time.perf_counter()
        fn()
        t.append(time.perf_counter() - t0)
    return 1000 * float(np.median(t))


def main():
    a = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    a.add_argument('checkpoint')
    a.add_argument('--data', default=os.path.join(WS, 'datasets', 'autorace_seg'))
    a.add_argument('--split', default='test')
    a.add_argument('--out', default=os.path.join(WS, 'results', 'part2_eval'))
    a.add_argument('--threads', type=int, default=16)
    args = a.parse_args()
    torch.set_num_threads(args.threads)
    data, out = Path(args.data), Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    rows = [r for r in csv.DictReader(open(data / 'index.csv')) if r['split'] == args.split]
    first = cv2.imread(str(data / args.split / 'images' / rows[0]['file']))
    h, w = first.shape[:2]
    camera = load_camera(w, h)
    rotation, translation = real_pose()
    bev = BirdsEye(camera, rotation, translation, View())
    detector = LaneDetector(bev, lane_params())
    lookup = camera_to_top(camera, bev, rotation, translation)
    r0 = int(round(CROP_TOP * h))
    regions = {'crop': np.zeros((h, w), bool)}
    regions['crop'][r0:] = True
    regions['view'] = regions['crop'] & (lookup[0] >= 0)
    model, size, ck = load_model(args.checkpoint)

    totals = {reg: {} for reg in regions}          # region -> group -> (n, classic, dl)
    records, examples = [], []
    for row in rows:
        image = cv2.imread(str(data / args.split / 'images' / row['file']))
        label = np.array(Image.open(data / args.split / 'masks' / row['file']))
        classic = classic_prediction(detector, bev, lookup, image)
        dl = dl_prediction(model, size, image, r0)
        rec = {'file': row['file'], **{k: row[k] for k in CONDITIONS}}
        for reg, region in regions.items():
            cc, dc = counts(classic, label, region), counts(dl, label, region)
            rec[f'{reg}_classic_mean_iou'] = round(scores(cc)['mean_iou'], 4)
            rec[f'{reg}_unet_mean_iou'] = round(scores(dc)['mean_iou'], 4)
            for key in ['all'] + [f'{g}={row[g]}' for g in CONDITIONS]:
                n, ct, dt = totals[reg].get(key, (0, {}, {}))
                totals[reg][key] = (n + 1, add(ct, cc), add(dt, dc))
        records.append(rec)
        examples.append((row, image, label, classic, dl))

    with open(out / 'per_image.csv', 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)

    image = examples[0][1]
    t_classic = timing(lambda: detector.masks(bev.warp(image)))
    t_dl = timing(lambda: dl_prediction(model, size, image, r0))
    md = [f'# P2.3b: U-Net vs Part I classic, {args.split} split ({len(rows)} images)', '',
          f'Checkpoint `{args.checkpoint}`: {ck["encoder"]}, input {size[0]}x{size[1]}, epoch '
          f'{ck["epoch"]}, validation mean IoU {ck["val"]["mean_iou"]:.3f}.', '',
          f'Regions: crop = rows {r0}-{h - 1} of the {w}x{h} image; view = the part of the crop '
          "the Part I bird's-eye view covers "
          f'({regions["view"].sum() / regions["crop"].sum():.0%}).',
          '',
          f'Time per frame on this computer ({args.threads} threads): classic warp + masks '
          f'{t_classic:.1f} ms; U-Net crop + resize + network + upsampling {t_dl:.1f} ms '
          '(PyTorch CPU).', '']
    for reg in ('view', 'crop'):
        t = totals[reg]
        order = ['all'] + sorted(k for k in t if k != 'all')
        groups = {k: t[k] for k in order}
        md += side_by_side(f'Region `{reg}`', groups)
        md += detail(f'Region `{reg}`: precision / recall, pixel accuracy', groups)
    (out / 'summary.md').write_text('\n'.join(md))

    # examples: the test images where the classic detector does worst, lights off and on
    for lights in ('off', 'on'):
        sel = [k for k, r in enumerate(records) if r['lights'] == lights]
        sel.sort(key=lambda k: records[k]['view_classic_mean_iou'])
        sheet = np.vstack([tile(*examples[k][1:], r0, regions['view']) for k in sel[:6]])
        cv2.imwrite(str(out / f'examples_lights_{lights}.jpg'), sheet,
                    [cv2.IMWRITE_JPEG_QUALITY, 88])
    print('\n'.join(md[:12]))
    print('written to', out)


if __name__ == '__main__':
    main()
