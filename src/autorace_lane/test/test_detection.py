"""Lane detection on synthetic top views with a known answer."""
from autorace_lane.birdseye import View
from autorace_lane.detection import (BOTH, circle_curvature, LaneDetector, LaneParams, LEFT,
                                     offset_path, RIGHT)
import cv2
import numpy as np
import pytest

VIEW = View(0.10, 0.80, 0.40, 0.005)


class FakeBirdsEye:
    """Top-view geometry only (no camera): every cell is visible."""

    def __init__(self, view=VIEW):
        self.view = view
        self.valid = np.ones(view.shape, bool)

    def to_metres(self, row, col):
        v = self.view
        return v.x_max - (row + 0.5) * v.resolution, v.y_half - (col + 0.5) * v.resolution

    def to_pixel(self, x, y):
        v = self.view
        return (v.x_max - x) / v.resolution - 0.5, (v.y_half - y) / v.resolution - 0.5


def render(centre_y, heading=0.0, radius=None, yellow=True, white=True, road=10,
           brightness=1.0, dashed_white=False, width=0.22):
    """Top view of a lane: centre at y = centre_y at x = 0, given heading, optional arc."""
    bev = FakeBirdsEye()
    img = np.full(VIEW.shape + (3,), road, np.uint8)
    s = np.linspace(0.0, 1.2, 600)
    if radius is None:
        cx = s * np.cos(heading)
        cy = centre_y + s * np.sin(heading)
        tx, ty = np.cos(heading) * np.ones_like(s), np.sin(heading) * np.ones_like(s)
    else:   # arc bending left (radius > 0) starting with the given heading
        a = heading + s / radius
        cx = radius * (np.sin(a) - np.sin(heading))
        cy = centre_y - radius * (np.cos(a) - np.cos(heading))
        tx, ty = np.cos(a), np.sin(a)
    nx, ny = -ty, tx                                   # left normal
    for show, sign, colour in ((yellow, 1, (0, 220, 230)), (white, -1, (235, 235, 235))):
        if not show:
            continue
        lx, ly = cx + sign * width / 2 * nx, cy + sign * width / 2 * ny
        rows, cols = bev.to_pixel(lx, ly)
        pts = np.stack([cols, rows], 1).round().astype(np.int32)
        if dashed_white and sign == -1:
            for i in range(0, len(pts) - 1, 40):
                cv2.polylines(img, [pts[i:i + 20]], False, colour, 5)
        else:
            cv2.polylines(img, [pts], False, colour, 5)       # 2.5 cm wide line
    if brightness != 1.0:
        gradient = np.linspace(1.0, brightness, VIEW.shape[1])[None, :, None]   # darker right
        img = np.clip(img * gradient, 0, 255).astype(np.uint8)
    return bev, img


def detect(img, bev, **params):
    return LaneDetector(bev, LaneParams(**params)).detect(img)


@pytest.mark.parametrize('offset', [0.0, 0.04, -0.05])
def test_straight_lane_offset(offset):
    bev, img = render(offset)
    r = detect(img, bev)
    assert r.status == BOTH
    assert r.lateral_offset == pytest.approx(offset, abs=0.01)
    assert r.heading_error == pytest.approx(0.0, abs=0.05)
    assert r.lane_width == pytest.approx(0.22, abs=0.02)
    assert abs(r.curvature) < 0.3


def test_heading():
    bev, img = render(0.0, heading=np.radians(15))
    r = detect(img, bev)
    assert np.degrees(r.heading_error) == pytest.approx(15, abs=4)


@pytest.mark.parametrize('radius', [0.5, -0.5])
def test_curve_sign_and_value(radius):
    bev, img = render(0.0, radius=radius)
    r = detect(img, bev)
    assert r.status == BOTH
    assert r.curvature == pytest.approx(1 / radius, rel=0.3)


@pytest.mark.parametrize('show_yellow, expected', [(True, LEFT), (False, RIGHT)])
def test_one_line_only(show_yellow, expected):
    bev, img = render(0.03, yellow=show_yellow, white=not show_yellow)
    r = detect(img, bev)
    assert r.status == expected
    assert r.lateral_offset == pytest.approx(0.03, abs=0.015)


def test_dim_light_adaptive_vs_fixed():
    """Image 3x darker on one side: adaptive masks still find both lines, fixed ones do not."""
    bev, img = render(0.0, brightness=0.35, road=5)
    assert detect(img, bev, mask_mode='adaptive').status == BOTH
    assert detect(img, bev, mask_mode='hsv').status != BOTH


def test_dashed_white_line():
    bev, img = render(0.02, dashed_white=True)
    r = detect(img, bev)
    assert r.status == BOTH
    assert r.lateral_offset == pytest.approx(0.02, abs=0.015)


def test_wide_white_block_is_not_a_line():
    bev, img = render(0.0, white=False)
    cv2.rectangle(img, (95, 30), (125, 70), (240, 240, 240), -1)   # 15 cm block
    r = detect(img, bev)
    assert r.white is None


def test_curvature_of_circle():
    t = np.linspace(0, 0.6, 30)
    pts = np.stack([0.5 * np.sin(t / 0.5), 0.5 - 0.5 * np.cos(t / 0.5)], 1)
    assert circle_curvature(pts) == pytest.approx(2.0, rel=0.05)
    assert circle_curvature(pts * [1, -1]) == pytest.approx(-2.0, rel=0.05)


@pytest.mark.parametrize('start', [-0.25, 0.25])
def test_orient_line_crossing_sideways(start):
    from autorace_lane.detection import orient
    # white line across the view 0.35 m ahead (hairpin to the left), walked from either end
    line = np.stack([np.full(20, 0.35), np.linspace(start, -start, 20)], 1)
    out = orient(line, yellow=False, margin=0.05)
    assert out[-1][1] > out[0][1]               # travel to the left: robot left of the white
    assert np.linalg.norm(out[0]) < 0.36        # starts at the point nearest to the robot
    ahead = np.stack([np.linspace(0.2, 0.6, 20), np.linspace(-0.02, -0.05, 20)], 1)
    assert np.allclose(orient(ahead, yellow=False, margin=0.05), ahead)   # in line: kept


def test_white_line_across_the_view_centre_on_the_robot_side():
    bev = FakeBirdsEye()
    img = np.full(VIEW.shape + (3,), 10, np.uint8)
    rows, cols = bev.to_pixel(np.full(2, 0.35), np.array([-0.35, 0.35]))
    cv2.line(img, (int(cols[0]), int(rows[0])), (int(cols[1]), int(rows[1])), (235, 235, 235), 5)
    r = detect(img, bev)
    assert r.status == RIGHT
    assert np.all(r.centre[:, 0] < 0.30)        # the centre is between the robot and the line


def test_white_balance_keeps_the_white_line_under_a_colour_cast():
    bev, img = render(0.0, road=40)
    warm = np.clip(img * np.array([0.7, 1.0, 1.3]), 0, 255).astype(np.uint8)   # BGR cast
    assert detect(warm, bev).status != BOTH                   # white line too saturated
    assert detect(warm, bev, white_balance=True).status == BOTH
    assert detect(img, bev, white_balance=True).status == BOTH


def test_offset_span_smooths_a_noisy_line():
    # straight line walked with a 3 mm wiggle (0, +3, 0, -3 mm): shifted 14 cm, the Part I
    # offset (span 1) tilts the shift by ~8 deg and moves points ~2 cm along the path, so
    # the centre path folds back on itself; span 2 keeps it going forward
    x = np.arange(0.2, 0.7, 0.02)
    wiggle = 0.003 * np.array([0, 1, 0, -1])[np.arange(len(x)) % 4]
    line = np.stack([x, 0.14 + wiggle], 1)
    one = offset_path(line, -0.14)
    two = offset_path(line, -0.14, span=2)
    assert np.diff(one[:, 0]).min() < 0
    assert np.diff(two[:, 0]).min() > 0
    assert np.abs(two[:, 1]).max() < 0.005
