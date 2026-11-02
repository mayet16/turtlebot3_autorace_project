#!/usr/bin/env python3
"""Cut the sign plates out of the ROBOTIS sign textures -> templates/sim/<name>.png (+ .mask.png).

The plate is the bounding box of the saturated (coloured) pixels; transparent pixels are
filled with the light grey of the simulated background. The physical plate size follows from
the sign box (0.12 m wide, 0.25 m high, texture stretched over it), saved in templates.yaml
(width, height, and height of the plate centre above the box centre).

  python3 scripts/make_sim_templates.py <autorace_sim models/turtlebot3_autorace_2020 dir>
"""
import os
import sys

import cv2
import numpy as np
import yaml

SIGNS = {  # template name: texture
    'construction': 'traffic_construction/materials/textures/traffic_construction.png',
    'intersection': 'traffic_intersection/materials/textures/traffic_intersection.png',
    'left': 'traffic_left/materials/textures/traffic_left.png',
    'right': 'traffic_right/materials/textures/traffic_right.png',
    'noentry': 'traffic_noentry/materials/textures/traffic_noentry.png',
    'parking': 'traffic_parking/materials/textures/traffic_parking.png',
    'stop': 'traffic_stop/materials/textures/traffic_stop.png',
    'tunnel': 'traffic_tunnel/materials/textures/tunnel.png',
}
BOX_W, BOX_H = 0.12, 0.25     # m, sign model box (all signs)
BACKGROUND = 215              # grey level of the sim background behind the signs


def main(models, out):
    os.makedirs(out, exist_ok=True)
    sizes = {}
    for name, texture in SIGNS.items():
        im = cv2.imread(os.path.join(models, texture), cv2.IMREAD_UNCHANGED)
        alpha = im[:, :, 3] > 0
        hsv = cv2.cvtColor(im[:, :, :3], cv2.COLOR_BGR2HSV)
        coloured = alpha & (hsv[:, :, 1] > 80) & (hsv[:, :, 2] > 60)
        ys, xs = np.nonzero(coloured)
        y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
        plate = im[y0:y1, x0:x1, :3].copy()
        plate[~alpha[y0:y1, x0:x1]] = BACKGROUND
        cv2.imwrite(os.path.join(out, name + '.png'), plate)
        # plate shape (the comparison ignores the background around it)
        shape = alpha[y0:y1, x0:x1].astype(np.uint8) * 255
        contours, _ = cv2.findContours(shape, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        filled = np.zeros_like(shape)
        cv2.drawContours(filled, contours, -1, 255, -1)
        cv2.imwrite(os.path.join(out, name + '.mask.png'), filled)
        sizes[name] = {'width_m': round(float(BOX_W * (x1 - x0) / im.shape[1]), 4),
                       'height_m': round(float(BOX_H * (y1 - y0) / im.shape[0]), 4),
                       # plate centre above the box centre (the texture is stretched over it)
                       'centre_z_m': round(float(BOX_H * (0.5 - (y0 + y1) / 2 / im.shape[0])),
                                           4)}
        print(name, plate.shape[:2], sizes[name])
    with open(os.path.join(out, 'templates.yaml'), 'w') as f:
        yaml.safe_dump({'source': 'ROBOTIS turtlebot3_autorace_2020 sign textures (Apache-2.0)',
                        'signs': sizes}, f, sort_keys=False)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else
         os.path.join(os.path.dirname(__file__), '..', 'templates', 'sim'))
