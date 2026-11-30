"""Image / mask pairs of the cropped AutoRace set, resizing and augmentation (NumPy + OpenCV).

Data: datasets/autorace_seg_crop/<split>/images|masks/<name>.png (800 x 300 crops, masks
0 background, 1 white_line, 2 yellow_line, 255 ignore; palette PNG read with PIL).
Images are resized to the network input (bilinear), masks with nearest neighbour so the class
values stay. Augmentation (training only): geometric changes are applied to the image and the
mask alike, colour changes to the image only.
"""
import csv
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

IGNORE = 255
MEAN = np.array([0.485, 0.456, 0.406], np.float32)    # ImageNet, RGB
STD = np.array([0.229, 0.224, 0.225], np.float32)


def load_split(root, split, size):
    """Return (images RGB uint8 N x H x W x 3, masks uint8 N x H x W, index rows) at size (w, h).

    Masks keep the dataset resolution in `full` for scoring: (images, masks, full, rows).
    """
    root = Path(root)
    rows = [r for r in csv.DictReader(open(root / 'index.csv')) if r['split'] == split]
    images, masks, full = [], [], []
    for r in rows:
        bgr = cv2.imread(str(root / split / 'images' / r['file']))
        mask = np.array(Image.open(root / split / 'masks' / r['file']))
        images.append(cv2.resize(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), size,
                                 interpolation=cv2.INTER_AREA))
        masks.append(cv2.resize(mask, size, interpolation=cv2.INTER_NEAREST))
        full.append(mask)
    return np.stack(images), np.stack(masks), full, rows


def normalise(images):
    """uint8 RGB N x H x W x 3 -> float32 N x 3 x H x W, ImageNet mean / std."""
    x = (images.astype(np.float32) / 255.0 - MEAN) / STD
    return np.ascontiguousarray(x.transpose(0, 3, 1, 2))


def augment(image, mask, rng):
    """Random training changes of one RGB image and its mask (copies are returned)."""
    h, w = mask.shape
    image, mask = image.copy(), mask.copy()
    if rng.random() < 0.5:                               # classes are by colour, not side
        image, mask = image[:, ::-1].copy(), mask[:, ::-1].copy()
    if rng.random() < 0.5:                               # small rotation about the bottom centre
        m = cv2.getRotationMatrix2D((w / 2, h), rng.uniform(-6, 6), 1.0)
        image = cv2.warpAffine(image, m, (w, h), flags=cv2.INTER_LINEAR,
                               borderMode=cv2.BORDER_REFLECT)
        mask = cv2.warpAffine(mask, m, (w, h), flags=cv2.INTER_NEAREST,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=IGNORE)
    hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV).astype(np.float32)
    hsv[..., 0] = (hsv[..., 0] + rng.uniform(-6, 6)) % 180          # hue (OpenCV 0..180)
    hsv[..., 1] *= rng.uniform(0.6, 1.4)                             # saturation
    hsv[..., 2] *= rng.uniform(0.55, 1.45)                           # brightness (lights off/on)
    image = cv2.cvtColor(np.clip(hsv, 0, 255).astype(np.uint8), cv2.COLOR_HSV2RGB)
    f = image.astype(np.float32)
    f = (f - f.mean()) * rng.uniform(0.7, 1.3) + f.mean()           # contrast
    if rng.random() < 0.3:
        f += rng.normal(0, rng.uniform(2, 8), f.shape)               # sensor noise
    image = np.clip(f, 0, 255).astype(np.uint8)
    if rng.random() < 0.25:                                          # motion / focus blur
        k = int(rng.choice([3, 5]))
        image = cv2.GaussianBlur(image, (k, k), 0)
    return image, mask


def batches(images, masks, batch_size, rng=None, train=False):
    """Yield (x float32 N x 3 x H x W, y int64 N x H x W); shuffled and augmented if train."""
    order = rng.permutation(len(images)) if train else np.arange(len(images))
    for k in range(0, len(order), batch_size):
        idx = order[k:k + batch_size]
        imgs, msks = images[idx], masks[idx]
        if train:
            pairs = [augment(i, m, rng) for i, m in zip(imgs, msks)]
            imgs = np.stack([p[0] for p in pairs])
            msks = np.stack([p[1] for p in pairs])
        yield normalise(imgs), msks.astype(np.int64)
