"""Turn the class-labelled AutoRace dataset into image / mask pairs for training (Part II, P2.0).

Usage: ros2 run autorace_dl prepare_dataset <dataset folder> [out folder] [--crop TOP]

Input (docs/DATASET.md): <split>/images/<folder>/<n>.png and <split>/labels/<folder>/<n>.json
(X-AnyLabeling polygons, labels white_line / yellow_line), splits train / validation / test.
One folder (train tb3_autorace_lights_on_inverse) has one-channel PNG masks instead of JSON:
0 background, 1 yellow line, 2 white line.

Output (default ~/autorace_ws/datasets/autorace_seg, not in git):
  <split>/images/<folder>__<n>.png   the camera image (copied)
  <split>/masks/<folder>__<n>.png    0 background, 1 white_line, 2 yellow_line, 255 ignore
                                     (pixels inside both a white and a yellow polygon); saved as
                                     palette PNG, so image viewers show the classes in colour
                                     while the pixel values stay 0/1/2/255 (read with PIL, not
                                     cv2.imread, which returns the colours)
  index.csv                          one row per image: split, file, conditions, label source
  sheet_<split>.jpg                  every image with its mask on top, for checking by eye
Splits are named train / val / test. Problems are printed; nothing is written for an image without
labels.

--crop TOP (P2.1b, ROI crop of the DL input): keep only the rows from TOP (fraction of the
height) to the bottom, full width, in the images and the masks alike. Fractions, so the same region
is cut from the 800x600 dataset images and the 640x480 camera frames (same 4:3 view). Default out
folder then ~/autorace_ws/datasets/autorace_seg_crop; crop.json records the fraction and the rows.
"""
import csv
import json
from pathlib import Path
import shutil
import sys

from autorace_dl.data import IGNORE
import cv2
import numpy as np
from PIL import Image

CLASSES = {'white_line': 1, 'yellow_line': 2}
SPLITS = {'train': 'train', 'validation': 'val', 'test': 'test'}
PNG_MASK = {1: CLASSES['yellow_line'], 2: CLASSES['white_line']}  # values of the PNG label masks
COLOURS = {1: (255, 0, 255), 2: (0, 255, 255), IGNORE: (0, 0, 255)}  # BGR, for the sheets
PALETTE = {0: (0, 0, 0), 1: (255, 255, 255), 2: (255, 220, 0), IGNORE: (255, 0, 0)}  # RGB, masks


def conditions(folder):
    """Acquisition conditions from a folder name such as tb3_autorace_circle_lights_off_inverse."""
    return {'lights': 'off' if 'lights_off' in folder else 'on',
            'track': 'circle' if 'circle' in folder else 'autorace',
            'ground': int('ground' in folder),
            'inverse': int('inverse' in folder),
            'bag': int('bag' in folder)}


def mask_from_json(path, shape):
    """Return (mask, problems) for an X-AnyLabeling JSON file."""
    data = json.loads(path.read_text())
    problems = []
    if (data.get('imageHeight'), data.get('imageWidth')) != shape:
        problems.append(f'size {data.get("imageWidth")}x{data.get("imageHeight")}')
    layers = {c: np.zeros(shape, np.uint8) for c in CLASSES.values()}
    for k, s in enumerate(data.get('shapes', [])):
        pts = np.array(s.get('points', []), np.float32).round().astype(np.int32)
        if s.get('label') not in CLASSES or s.get('shape_type') != 'polygon' or len(pts) < 3:
            problems.append(f'shape {k}: {s.get("label")} {s.get("shape_type")} {len(pts)} points')
            continue
        cv2.fillPoly(layers[CLASSES[s['label']]], [pts], 1)
    white, yellow = layers[CLASSES['white_line']], layers[CLASSES['yellow_line']]
    mask = np.zeros(shape, np.uint8)
    mask[white > 0] = CLASSES['white_line']
    mask[yellow > 0] = CLASSES['yellow_line']
    mask[(white > 0) & (yellow > 0)] = IGNORE
    return mask, problems


def mask_from_png(path, shape):
    """Return (mask, problems) for a one-channel PNG label mask (values in PNG_MASK)."""
    raw = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if raw is None or raw.ndim != 2 or raw.shape != shape:
        return None, [f'PNG mask {None if raw is None else raw.shape}, image {shape}']
    problems = [f'PNG mask value {v}' for v in np.unique(raw) if v and v not in PNG_MASK]
    mask = np.zeros(shape, np.uint8)
    for value, cls in PNG_MASK.items():
        mask[raw == value] = cls
    return mask, problems


def save_mask(path, mask):
    """Write the mask as a palette PNG (class values kept, shown in colour by viewers)."""
    img = Image.fromarray(mask, mode='P')
    palette = [0] * 768
    for value, rgb in PALETTE.items():
        palette[3 * value:3 * value + 3] = rgb
    img.putpalette(palette)
    img.save(path)


def crop_rows(height, top):
    """First row kept by the ROI crop (rows top * height .. height - 1)."""
    return int(round(top * height))


def overlay(image, mask, text, width=320):
    """Return a small tile: the image with the mask classes painted on top and a caption."""
    img = image.copy()
    for value, colour in COLOURS.items():
        img[mask == value] = (0.35 * img[mask == value] + 0.65 * np.array(colour)).astype(np.uint8)
    tile = cv2.resize(img, (width, width * img.shape[0] // img.shape[1]))
    cv2.rectangle(tile, (0, 0), (width, 16), (0, 0, 0), -1)
    cv2.putText(tile, text, (3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
    return tile


def sheet(tiles, columns=8):
    """Return the tiles as one image, `columns` per row."""
    while len(tiles) % columns:
        tiles.append(np.zeros_like(tiles[0]))
    return np.vstack([np.hstack(tiles[k:k + columns]) for k in range(0, len(tiles), columns)])


def prepare(src, out, crop=None):
    """Write the image / mask pairs, the index and the sheets; return the problems found.

    crop: None for the full frame, else the top fraction of the ROI crop (see --crop).
    """
    src, out = Path(src), Path(out)
    problems, rows, lost = [], [], []
    for split, name in SPLITS.items():
        tiles = []
        for d in ('images', 'masks'):
            (out / name / d).mkdir(parents=True, exist_ok=True)
        for image_path in sorted((src / split / 'images').glob('*/*.png')):
            folder, stem = image_path.parent.name, image_path.stem
            image = cv2.imread(str(image_path))
            shape = image.shape[:2]
            js = src / split / 'labels' / folder / (stem + '.json')
            png = src / split / 'labels' / folder / (stem + '.png')
            if js.exists():
                mask, found = mask_from_json(js, shape)
                source = 'json'
            elif png.exists():
                mask, found = mask_from_png(png, shape)
                source = 'png'
            else:
                problems.append(f'{split}/{folder}/{stem}: no labels')
                continue
            problems += [f'{split}/{folder}/{stem}: {p}' for p in found]
            if mask is None:
                continue
            file = f'{folder}__{stem}.png'
            if crop is None:
                shutil.copy2(image_path, out / name / 'images' / file)
            else:
                r0 = crop_rows(shape[0], crop)
                labelled = np.count_nonzero((mask == 1) | (mask == 2))
                cut = np.count_nonzero((mask[:r0] == 1) | (mask[:r0] == 2))
                lost.append(100 * cut / max(labelled, 1))
                image, mask = image[r0:], mask[r0:]
                cv2.imwrite(str(out / name / 'images' / file), image)
            save_mask(out / name / 'masks' / file, mask)
            px = mask.size
            rows.append({'split': name, 'file': file, 'folder': folder, 'source': source,
                         **conditions(folder),
                         'white_pct': round(100 * np.count_nonzero(mask == 1) / px, 3),
                         'yellow_pct': round(100 * np.count_nonzero(mask == 2) / px, 3),
                         'ignore_px': int(np.count_nonzero(mask == IGNORE))})
            tag = f'{folder.replace("tb3_autorace_", "")} {stem}'
            tiles.append(overlay(image, mask, tag))
        if tiles:
            cv2.imwrite(str(out / f'sheet_{name}.jpg'), sheet(tiles),
                        [cv2.IMWRITE_JPEG_QUALITY, 85])
    if crop is not None:
        h = cv2.imread(str(next((src / 'train' / 'images').glob('*/*.png')))).shape[0]
        (out / 'crop.json').write_text(json.dumps(
            {'top': crop, 'dataset_800x600_rows': [crop_rows(h, crop), h],
             'camera_640x480_rows': [crop_rows(480, crop), 480], 'columns': 'all'},
            indent=1) + '\n')
        print(f'crop from {crop:.3f} of the height: label pixels cut off per image '
              f'mean {np.mean(lost):.2f} %, max {np.max(lost):.2f} %')
    with open(out / 'index.csv', 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    return problems, rows


def summary(rows):
    """Print images and class pixel shares per split."""
    print(f'{"split":6s} {"images":>6s} {"json":>5s} {"png":>4s} {"white %":>8s} {"yellow %":>9s}')
    for name in SPLITS.values():
        r = [x for x in rows if x['split'] == name]
        if r:
            print(f'{name:6s} {len(r):6d} {sum(x["source"] == "json" for x in r):5d} '
                  f'{sum(x["source"] == "png" for x in r):4d} '
                  f'{np.mean([x["white_pct"] for x in r]):8.2f} '
                  f'{np.mean([x["yellow_pct"] for x in r]):9.2f}')


def main():
    args = sys.argv[1:]
    crop = None
    if '--crop' in args:
        k = args.index('--crop')
        crop = float(args[k + 1])
        del args[k:k + 2]
    name = 'autorace_seg' if crop is None else 'autorace_seg_crop'
    default = Path('~/autorace_ws/datasets').expanduser() / name
    out = args[1] if len(args) > 1 else default
    problems, rows = prepare(args[0], out, crop)
    summary(rows)
    for p in problems:
        print('  ' + p)
    print('OK' if not problems else f'{len(problems)} problem(s)')
    print('written to', out)


if __name__ == '__main__':
    main()
