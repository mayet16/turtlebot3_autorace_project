"""Check X-AnyLabeling annotations of one image folder and draw them for review (T12).

Usage: python3 tools/check_labels.py <image folder> [out.png]

The class agreed on (docs/DATASET.md): one JSON per image in <folder>/seg/, polygons only,
labels exactly white_line, yellow_line (and track if the class adds it). Reports images without
a JSON, wrong label names, non-polygon shapes, polygons with < 3 points and image size
mismatches, then writes a contact sheet: each image with its polygons filled (white_line red,
yellow_line blue, track green), so missing or sloppy masks are easy to spot.
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np

LABELS = {'white_line': (60, 60, 255), 'yellow_line': (255, 120, 0), 'track': (60, 220, 60)}


def check(folder):
    """Return (problems, items): items = (image path, shapes) of the labelled images."""
    folder = Path(folder)
    problems, items = [], []
    for image in sorted(folder.glob('*.png')):
        js = folder / 'seg' / (image.stem + '.json')
        if not js.exists():
            problems.append(f'{image.name}: no seg/{js.name}')
            continue
        data = json.loads(js.read_text())
        shapes = data.get('shapes', [])
        if not shapes:
            problems.append(f'{js.name}: no shapes')
        h, w = cv2.imread(str(image)).shape[:2]
        if (data.get('imageHeight'), data.get('imageWidth')) != (h, w):
            problems.append(f'{js.name}: size {data.get("imageWidth")}x{data.get("imageHeight")}'
                            f' != image {w}x{h}')
        for k, s in enumerate(shapes):
            if s.get('label') not in LABELS:
                problems.append(f'{js.name} shape {k}: label "{s.get("label")}"')
            if s.get('shape_type') != 'polygon':
                problems.append(f'{js.name} shape {k}: type {s.get("shape_type")}, not polygon')
            if len(s.get('points', [])) < 3:
                problems.append(f'{js.name} shape {k}: {len(s.get("points", []))} points')
        items.append((image, shapes))
    return problems, items


def overlay(image, shapes):
    """Return the image with its polygons filled and the label counts on top."""
    img = cv2.imread(str(image))
    fill = img.copy()
    for s in shapes:
        pts = np.array(s.get('points', []), np.float32).round().astype(np.int32)
        if len(pts) >= 3:
            colour = LABELS.get(s.get('label'), (255, 255, 255))
            cv2.fillPoly(fill, [pts], colour)
            cv2.polylines(img, [pts], True, colour, 2)
    img = cv2.addWeighted(img, 0.55, fill, 0.45, 0)
    counts = {}
    for s in shapes:
        counts[s.get('label')] = counts.get(s.get('label'), 0) + 1
    text = image.stem + '  ' + ' '.join(f'{k}:{v}' for k, v in counts.items())
    cv2.rectangle(img, (0, 0), (img.shape[1], 40), (0, 0, 0), -1)
    cv2.putText(img, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
    return img


def sheet(items, columns=4, width=400):
    """Return a contact sheet of the labelled images (None if there are none)."""
    tiles = [cv2.resize(overlay(i, s), (width, width * 3 // 4)) for i, s in items]
    if not tiles:
        return None
    while len(tiles) % columns:
        tiles.append(np.zeros_like(tiles[0]))
    rows = [np.hstack(tiles[k:k + columns]) for k in range(0, len(tiles), columns)]
    return np.vstack(rows)


if __name__ == '__main__':
    folder = sys.argv[1]
    problems, items = check(folder)
    total = len(list(Path(folder).glob('*.png')))
    print(f'{len(items)}/{total} images labelled')
    for p in problems:
        print('  ' + p)
    print('OK' if not problems else f'{len(problems)} problem(s)')
    if len(sys.argv) > 2:
        img = sheet(items)
        if img is not None:
            cv2.imwrite(sys.argv[2], img)
            print('sheet:', sys.argv[2])
