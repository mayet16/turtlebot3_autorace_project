"""T08.2: traffic light lamp detection by rules, on drawn scenes."""
from autorace_missions.traffic_light import detect_light, LAMP_H
import cv2
import numpy as np
import pytest

K = [[190.0, 0, 200.0], [0, 190.0, 150.0], [0, 0, 1]]
BGR = {'red': (0, 0, 230), 'yellow': (0, 230, 230), 'green': (0, 200, 0)}


def scene(colour, lamp_h=20, x=250, y=60, floor_behind=False):
    """Return a sim-like image with a light: black housing, one lit lamp (index by colour)."""
    image = np.full((300, 400, 3), 215, np.uint8)
    image[150:] = 20                                     # black floor
    w = int(lamp_h * 1.5)
    hw, hh = int(w * 1.29), int(lamp_h * 4)
    hx, hy = x - (hw - w) // 2, y
    cv2.rectangle(image, (hx, hy), (hx + hw, hy + hh), (15, 15, 15), -1)
    if floor_behind:
        image[hy + hh - lamp_h - 5:hy + hh + 5, :] = 20  # floor behind the bottom lamp
        cv2.rectangle(image, (hx, hy), (hx + hw, hy + hh), (15, 15, 15), -1)
    row = {'red': 0, 'yellow': 1, 'green': 2}[colour]
    cy = hy + int((row + 0.6) * hh / 3.2)
    cv2.ellipse(image, (x + w // 2, cy), (w // 2, lamp_h // 2), 0, 0, 360, BGR[colour], -1)
    return image


@pytest.mark.parametrize('colour', ['red', 'yellow', 'green'])
def test_lit_lamp_found(colour):
    light = detect_light(scene(colour), K)
    assert light is not None and light.colour == colour
    assert light.distance == pytest.approx(190 * LAMP_H / 20, rel=0.15)


def test_green_lamp_with_floor_behind():
    light = detect_light(scene('green', floor_behind=True), K)
    assert light is not None and light.colour == 'green'


def test_no_light_on_lane_dash_or_sign():
    image = np.full((300, 400, 3), 215, np.uint8)
    image[150:] = 20
    cv2.ellipse(image, (200, 200), (20, 8), 0, 0, 360, (0, 230, 230), -1)   # yellow dash
    cv2.circle(image, (100, 60), 20, (0, 0, 220), -1)                       # STOP-like plate
    cv2.putText(image, 'STOP', (84, 66), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    cv2.rectangle(image, (97, 80), (103, 150), (20, 20, 20), -1)            # its black post
    assert detect_light(image, K) is None
