"""T08.1: sign detector on synthetic images (templates drawn into a scene)."""
import math
import os

from autorace_missions.sign_rules import RuleClassifier
from autorace_missions.signs import candidates, load_templates, SignDetector, SignParams
import cv2
import numpy as np
import pytest

TEMPLATES = os.path.join(os.path.dirname(__file__), '..', 'templates', 'sim')
K = [[190.0, 0, 200.0], [0, 190.0, 150.0], [0, 0, 1]]


@pytest.fixture(scope='module')
def data():
    return load_templates(TEMPLATES)


def scene(template, mask, height, x=150, y=40):
    """Return a 400 x 300 sim-like image with one sign plate of `height` px at (x, y)."""
    image = np.full((300, 400, 3), 215, np.uint8)
    image[150:] = 20                                      # dark floor below the horizon
    w = int(template.shape[1] * height / template.shape[0])
    plate = cv2.resize(template, (w, height), interpolation=cv2.INTER_AREA)
    m = cv2.resize(mask, (w, height))[:, :, None] / 255.0
    roi = image[y:y + height, x:x + w]
    image[y:y + height, x:x + w] = (m * plate + (1 - m) * roi).astype(np.uint8)
    return image


@pytest.mark.parametrize('method', ['rules', 'template'])
@pytest.mark.parametrize('name', ['left', 'right', 'stop', 'noentry', 'parking', 'tunnel',
                                  'intersection', 'construction'])
def test_detects_the_right_sign(data, method, name):
    templates, sizes = data
    detector = SignDetector(templates, sizes, SignParams(method=method))
    image = scene(*templates[name], height=40)
    found = detector.detect(image, K)
    assert [d.name for d in found] == [name]
    # distance from the plate height: 40 px with fy 190
    assert found[0].distance == pytest.approx(190 * sizes[name]['height_m'] / 40, rel=0.1)
    assert found[0].bearing > 0                           # left of the image centre


def test_no_sign_no_detection(data):
    templates, sizes = data
    image = np.full((300, 400, 3), 215, np.uint8)
    image[150:] = 20
    cv2.circle(image, (100, 60), 12, (0, 0, 200), -1)     # a red lamp: no white inside
    cv2.rectangle(image, (200, 60), (290, 75), (0, 0, 200), -1)   # wide red bar
    cv2.rectangle(image, (230, 62), (245, 73), (255, 255, 255), -1)
    assert SignDetector(templates, sizes).detect(image, K) == []


def test_cut_signs_are_ignored(data):
    templates, _ = data
    image = scene(*templates['stop'], height=40, x=0)    # touches the left border
    assert candidates(image, SignParams()) == []


@pytest.mark.parametrize('name', ['left', 'right'])
def test_arrow_with_side_face_strip(data, name):
    """The sign box's narrow side face shows a squeezed copy: a strip next to the plate."""
    templates, _ = data
    image, mask = templates[name]
    plate = cv2.resize(image, (40, 40), interpolation=cv2.INTER_AREA)
    crop = np.full((44, 50, 3), 215, np.uint8)
    crop[2:42, 8:48] = plate
    crop[4:40, 2:5] = (180, 90, 0)                        # blue strip on the left
    assert RuleClassifier(templates).classify(crop)[0] == name


def test_squeezed_sign_still_named(data):
    """A sign seen 50 deg aside is narrower: same name."""
    templates, sizes = data
    image, mask = templates['stop']
    narrow = cv2.resize(image, (int(image.shape[1] * math.cos(math.radians(50))),
                                image.shape[0]))
    narrow_mask = cv2.resize(mask, (narrow.shape[1], narrow.shape[0]))
    found = SignDetector(templates, sizes).detect(scene(narrow, narrow_mask, 40), K)
    assert [d.name for d in found] == ['stop']
