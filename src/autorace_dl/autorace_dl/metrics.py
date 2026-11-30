"""Segmentation metrics of Part II, shared by the classic baseline and the DL detector.

Classes: 0 background, 1 white_line, 2 yellow_line; label 255 = ignore (left out everywhere).
Counts are summed over all images of a group first, then turned into scores (dataset-level IoU,
the usual way: small images or empty masks do not get the same weight as full ones).
  IoU  = TP / (TP + FP + FN)
  Dice = 2 TP / (2 TP + FP + FN)
  precision = TP / (TP + FP), recall = TP / (TP + FN)
  pixel accuracy = correct pixels / scored pixels (all classes; high even for an empty prediction,
                   because the lines are only a few % of the pixels)
"""
import numpy as np

CLASS_NAMES = {1: 'white', 2: 'yellow'}
IGNORE = 255


def counts(pred, label, region=None):
    """Per-image counts: {class: [TP, FP, FN]} and [correct, scored] pixels.

    pred, label: H x W class maps; region: optional bool mask of the pixels to score.
    """
    keep = label != IGNORE
    if region is not None:
        keep &= region
    p, t = pred[keep], label[keep]
    out = {c: np.array([np.count_nonzero((p == c) & (t == c)),
                        np.count_nonzero((p == c) & (t != c)),
                        np.count_nonzero((p != c) & (t == c))], np.int64)
           for c in CLASS_NAMES}
    out['acc'] = np.array([np.count_nonzero(p == t), p.size], np.int64)
    return out


def add(total, c):
    """Add the counts c into total (in place) and return total."""
    for k, v in c.items():
        total[k] = total.get(k, 0) + v
    return total


def scores(total):
    """Scores from summed counts: per class IoU / Dice / precision / recall, means, accuracy."""
    out = {}
    for c, name in CLASS_NAMES.items():
        tp, fp, fn = total[c]
        out[f'{name}_iou'] = tp / max(tp + fp + fn, 1)
        out[f'{name}_dice'] = 2 * tp / max(2 * tp + fp + fn, 1)
        out[f'{name}_prec'] = tp / max(tp + fp, 1)
        out[f'{name}_rec'] = tp / max(tp + fn, 1)
    out['mean_iou'] = np.mean([out[f'{n}_iou'] for n in CLASS_NAMES.values()])
    out['mean_dice'] = np.mean([out[f'{n}_dice'] for n in CLASS_NAMES.values()])
    out['pixel_acc'] = total['acc'][0] / max(total['acc'][1], 1)
    return out
