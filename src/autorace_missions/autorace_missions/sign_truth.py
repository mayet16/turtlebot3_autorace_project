"""Which signs the simulated camera sees (ground truth for the sign benchmark, sim only).

A sign is a 0.12 x 0.025 x 0.25 m box with the sign texture on both large faces (local y is
the face normal). The plate centre is `centre_z_m` above the box centre (templates.yaml).
A sign counts as visible when its plate centre projects inside the image, it is between
`min_distance` and `max_distance` from the camera, and the camera looks at a face (angle
between the face normal and the line of sight < `max_angle`). Occlusion is not checked.
"""
import math

import numpy as np

# world model name -> sign name (pl_left is the same left arrow at the parking)
MODEL_SIGN = {
    'traffic_intersection': 'intersection', 'traffic_left': 'left', 'traffic_right': 'right',
    'traffic_noentry': 'noentry', 'traffic_construction': 'construction',
    'traffic_parking': 'parking', 'traffic_pl_left': 'left', 'traffic_stop': 'stop',
    'traffic_tunnel': 'tunnel',
}


def signs_from_world(world_text, plates):
    """[(sign name, x, y, z, yaw, width, height)] from the world SDF text.

    plates: templates.yaml 'signs' dict (width_m, height_m, centre_z_m per sign).
    """
    import re
    out = []
    for model, pose in re.findall(r'turtlebot3_autorace_2020/(\w+)</uri>\s*<pose>([^<]+)',
                                  world_text):
        if model in MODEL_SIGN:
            name = MODEL_SIGN[model]
            x, y, z, _, _, yaw = map(float, pose.split())
            p = plates[name]
            out.append((name, x, y, z + p['centre_z_m'], yaw, p['width_m'], p['height_m']))
    return out


def camera_pose(x, y, yaw, mount):
    """Camera position (world) and rotation world <- optical frame, for a robot at x, y, yaw.

    mount: dict x, y, z, pitch (> 0 = down) of camera_link in base_footprint.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    pos = np.array([x + c * mount['x'] - s * mount['y'], y + s * mount['x'] + c * mount['y'],
                    mount['z']])
    cp, sp = math.cos(mount['pitch']), math.sin(mount['pitch'])
    # camera_link axes in the world (x forward, y left, z up), pitched down by `pitch`
    fwd = np.array([c * cp, s * cp, -sp])
    left = np.array([-s, c, 0.0])
    up = np.cross(fwd, left)
    # optical frame: x right, y down, z forward
    rot = np.stack([-left, -up, fwd], axis=1)
    return pos, rot


def visible_signs(signs, robot, K, size, mount, min_distance=0.15, max_distance=1.5,
                  max_angle_deg=60.0):
    """[(name, distance, u, v, w_px, h_px)] of the signs in view from robot = (x, y, yaw)."""
    pos, rot = camera_pose(*robot, mount)
    fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
    out = []
    for name, sx, sy, sz, syaw, width, height in signs:
        d = np.array([sx, sy, sz]) - pos
        dist = float(np.linalg.norm(d))
        if not min_distance <= dist <= max_distance:
            continue
        normal = np.array([-math.sin(syaw), math.cos(syaw), 0.0])
        if abs(normal @ d) / dist < math.cos(math.radians(max_angle_deg)):
            continue
        p = rot.T @ d
        if p[2] <= 0.05:
            continue
        u, v = fx * p[0] / p[2] + cx, fy * p[1] / p[2] + cy
        if 0 <= u < size[0] and 0 <= v < size[1]:
            out.append((name, dist, float(u), float(v), fx * width / p[2], fy * height / p[2]))
    return out
