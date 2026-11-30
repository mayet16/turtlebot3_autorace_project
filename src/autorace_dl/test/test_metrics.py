"""Segmentation metrics on small masks with a known answer."""
from autorace_dl.metrics import add, counts, IGNORE, scores
import numpy as np
import pytest


def test_perfect_prediction():
    label = np.zeros((4, 6), np.uint8)
    label[:, 1] = 1
    label[:, 4] = 2
    s = scores(counts(label.copy(), label))
    assert s['white_iou'] == s['yellow_iou'] == s['mean_dice'] == s['pixel_acc'] == 1.0


def test_known_counts():
    label = np.zeros((1, 10), np.uint8)
    label[0, :4] = 1                      # 4 white pixels
    pred = np.zeros_like(label)
    pred[0, 2:6] = 1                      # TP 2, FP 2, FN 2
    s = scores(counts(pred, label))
    assert s['white_iou'] == pytest.approx(2 / 6)
    assert s['white_dice'] == pytest.approx(4 / 8)
    assert s['white_prec'] == s['white_rec'] == pytest.approx(0.5)
    assert s['pixel_acc'] == pytest.approx(6 / 10)
    assert s['yellow_iou'] == 0.0         # class absent in both: no division by zero


def test_ignore_and_region_left_out():
    label = np.array([[1, 1, IGNORE, 0]], np.uint8)
    pred = np.array([[1, 0, 1, 1]], np.uint8)
    c = counts(pred, label)
    assert list(c[1]) == [1, 1, 1]        # the ignore pixel is not a false positive
    region = np.array([[True, False, True, False]])
    c = counts(pred, label, region)
    assert list(c[1]) == [1, 0, 0] and list(c['acc']) == [1, 1]


def test_counts_summed_over_images():
    a = np.array([[1, 1, 0, 0]], np.uint8)
    b = np.array([[1, 0, 0, 0]], np.uint8)
    total = add(add({}, counts(a, a)), counts(b, a))
    assert list(total[1]) == [3, 0, 1]
    assert scores(total)['white_iou'] == pytest.approx(3 / 4)
