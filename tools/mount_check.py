"""Camera mount check for the real robot (T10): tilt and height from one straight-lane image.

  python3 tools/mount_check.py <image.png> [options]
  python3 tools/mount_check.py --grab /camera/image_raw/compressed [options]   # one frame

Put the robot on a STRAIGHT part of the track, in the middle of its lane, pointing along it.
The yellow and the white line are parallel on the floor, so in the image they meet at one
point (the vanishing point). Its height in the undistorted image gives the camera tilt:

  pitch = atan(-y_v)          (y_v: vanishing point in normalised image coordinates)

and its side position gives the robot heading against the lane. With the tilt known, the
distance between the two lines on the floor is proportional to the camera height, so the
measured lane width (line centre to line centre, tape measure) gives the height:

  mount_z = lane_width / (line distance computed for a camera 1 m high)

Options:
  --calibration FILE   camera calibration yaml (default: the lab 800x600 calibration)
  --lane-width M       measured lane width, line centre to line centre (default 0.22)
  --mount-x M          camera ahead of the wheel axle (default 0.076, measure it)
  --mount-z M          measured camera height: compared with the estimate (optional)
  --roi F              only the bottom fraction F of the image is searched (default 0.5)
  --out PREFIX         check images PREFIX_lines.png and PREFIX_top.png (default mount_check)

Result: the mount_pitch / mount_z values for config/real.yaml, and a bird's-eye view drawn
with them: on a straight lane its two lines must be straight, parallel and vertical.
"""
import argparse
import os
import sys

import cv2
import numpy as np
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src',
                                'autorace_lane'))
from autorace_lane.birdseye import BirdsEye, mount_pose, View  # noqa: E402
from autorace_lane.camera_models import Pinhole  # noqa: E402

DEFAULT_CALIBRATION = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src',
                                   'autorace_lane', 'config', 'calibration',
                                   'tb3_camera_800x600.yaml')


def load_camera(path, width, height):
    with open(path) as f:
        c = yaml.safe_load(f)
    camera = Pinhole(c['camera_matrix']['data'], c['distortion_coefficients']['data'],
                     c['image_width'], c['image_height'])
    if (width, height) != (camera.width, camera.height):   # same view, other resolution
        print(f'image {width}x{height}, calibration {camera.width}x{camera.height}: '
              'calibration scaled (same tilt and lane width as at 800x600 = no crop)')
        camera = camera.scaled(width, height)
    return camera


def line_masks(image, roi):
    """Yellow and white line pixels in the bottom part of the camera image."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    rows = image.shape[0]
    keep = np.zeros(h.shape, bool)
    keep[int((1 - roi) * rows):] = True
    # local contrast (white top-hat): a line is narrow and brighter than the floor beside it;
    # wide bright areas (window reflections on the floor) are not
    size = max(15, image.shape[1] // 25) | 1
    contrast = cv2.morphologyEx(v, cv2.MORPH_TOPHAT,
                                cv2.getStructuringElement(cv2.MORPH_RECT, (size, size)))
    yellow = keep & (h >= 15) & (h <= 40) & (s >= 80) & (v >= 40)
    white = keep & (s <= 60) & (contrast >= 50)
    return yellow, white


def largest_component(mask, right_of=None):
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
    best, area = None, 0
    for i in range(1, count):
        if right_of is not None and centroids[i][0] <= right_of:
            continue
        if stats[i, cv2.CC_STAT_AREA] > area:
            best, area = i, stats[i, cv2.CC_STAT_AREA]
    return None if best is None else labels == best


def fit_line(camera, mask):
    """Line through the mask pixels in normalised undistorted coordinates: (point, direction)."""
    v, u = np.nonzero(mask)
    pixels = np.stack([u, v], 1).astype(np.float64)
    if len(pixels) > 4000:
        pixels = pixels[np.random.default_rng(0).choice(len(pixels), 4000, replace=False)]
    norm = cv2.undistortPoints(pixels.reshape(-1, 1, 2), camera.k, camera.d).reshape(-1, 2)
    keep = np.ones(len(norm), bool)
    for tolerance in (0.15, 0.08, 0.05):     # drop a bend or a junction piece of the mask
        dx, dy, x0, y0 = cv2.fitLine(norm[keep].astype(np.float32), cv2.DIST_HUBER, 0,
                                     0.01, 0.01).ravel()
        distance = np.abs((norm[:, 0] - x0) * dy - (norm[:, 1] - y0) * dx)
        keep = distance < tolerance
    return np.array([x0, y0]), np.array([dx, dy]), norm[keep]


def intersect(p1, d1, p2, d2):
    a = np.array([d1, -d2]).T
    t = np.linalg.solve(a, p2 - p1)
    return p1 + t[0] * d1


def to_floor(norm_points, pitch, height):
    """Normalised image points -> floor points (x forward, y left) for a camera at height."""
    rotation, _ = mount_pose(0.0, 0.0, height, pitch)
    rays = np.c_[norm_points, np.ones(len(norm_points))] @ rotation.T
    scale = -height / rays[:, 2]
    return (rays * scale[:, None])[:, :2], scale > 0


def grab(topic):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, Image
    rclpy.init()
    node = rclpy.create_node('mount_check_grab')
    got = []
    compressed = topic.endswith('compressed')

    def on_image(msg):
        if compressed:
            got.append(cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR))
        else:
            from cv_bridge import CvBridge
            got.append(CvBridge().imgmsg_to_cv2(msg, desired_encoding='bgr8'))

    node.create_subscription(CompressedImage if compressed else Image, topic, on_image,
                             qos_profile_sensor_data)
    while rclpy.ok() and not got:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.try_shutdown()
    return got[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('image', nargs='?')
    ap.add_argument('--grab')
    ap.add_argument('--calibration', default=DEFAULT_CALIBRATION)
    ap.add_argument('--lane-width', type=float, default=0.22)
    ap.add_argument('--mount-x', type=float, default=0.076)
    ap.add_argument('--mount-z', type=float)
    ap.add_argument('--roi', type=float, default=0.5)
    ap.add_argument('--out', default='mount_check')
    a = ap.parse_args()
    if a.grab:
        image = grab(a.grab)
        cv2.imwrite(a.out + '_raw.png', image)
    else:
        image = cv2.imread(a.image)
    camera = load_camera(a.calibration, image.shape[1], image.shape[0])

    yellow, white = line_masks(image, a.roi)
    yellow = largest_component(yellow)
    if yellow is None:
        sys.exit('no yellow line found (lighting? --roi?): see the check image')
    white = largest_component(white, right_of=np.nonzero(yellow)[1].mean())
    if white is None:
        sys.exit('no white line found right of the yellow line (lighting? --roi?)')
    py, dy, ny = fit_line(camera, yellow)
    pw, dw, nw = fit_line(camera, white)
    vp = intersect(py, dy, pw, dw)
    pitch = float(np.arctan(-vp[1]))

    # heading of the lane seen from the robot (vanishing direction on the floor)
    rotation, _ = mount_pose(0.0, 0.0, 1.0, pitch)
    g = rotation @ np.array([vp[0], vp[1], 1.0])
    heading = float(np.degrees(np.arctan2(g[1], g[0])))

    # line distance on the floor for a camera 1 m high: perpendicular to the lane direction
    fy, oky = to_floor(ny, pitch, 1.0)
    fw, okw = to_floor(nw, pitch, 1.0)
    normal = np.array([-np.sin(np.radians(heading)), np.cos(np.radians(heading))])
    side_y, side_w = np.median(fy[oky] @ normal), np.median(fw[okw] @ normal)
    width_1m = side_y - side_w
    if not (np.isfinite(width_1m) and width_1m > 0 and abs(heading) < 20):
        sys.exit(f'no usable straight lane (robot {-heading:+.0f} deg against the lines found): '
                 'place the robot on a straight part, centred, pointing along the lane')
    height = a.lane_width / width_1m
    centre = (side_y + side_w) / 2 * height        # lane centre left of the camera (m)

    print(f'vanishing point (normalised) x {vp[0]:+.3f} y {vp[1]:+.3f}')
    print(f'mount_pitch {pitch:.3f} rad ({np.degrees(pitch):.1f} deg, > 0 = looking down)')
    print(f'mount_z     {height:.3f} m (from the lane width {a.lane_width:.3f} m)')
    if a.mount_z:
        print(f'  measured mount_z {a.mount_z:.3f} m -> lane width seen '
              f'{a.mount_z * width_1m:.3f} m (measured {a.lane_width:.3f} m)')
    print(f'robot heading against the lane {-heading:+.1f} deg, lane centre '
          f'{100 * centre:+.1f} cm left of the camera (place the robot straight and centred)')
    z = a.mount_z or height
    print(f'\nconfig/real.yaml:\n    mount_x: {a.mount_x}\n    mount_z: {z:.3f}\n'
          f'    mount_pitch: {pitch:.3f}')
    print('or live: ros2 param set /lane_detector mount_pitch', f'{pitch:.3f}')

    # check images: fitted lines on the camera image, bird's-eye view with these values
    lines = image.copy()
    lines[yellow] = (0, 255, 255)
    lines[white] = (255, 0, 255)
    for p, d, pts in ((py, dy, ny), (pw, dw, nw)):
        t = (pts - p) @ d                                       # along the fitted line
        ts = np.linspace(t.min() - 0.3, t.max() + 0.3, 200)
        px = camera.project(np.c_[p[0] + ts * d[0], p[1] + ts * d[1], np.ones(len(ts))])
        px = px[np.isfinite(px).all(1)].astype(np.int32)
        cv2.polylines(lines, [px.reshape(-1, 1, 2)], False, (0, 0, 255), 2)
    cv2.imwrite(a.out + '_lines.png', lines)
    view = View()
    bev = BirdsEye(camera, *mount_pose(a.mount_x, 0.0, z, pitch), view)
    top = bev.warp(image)
    for x in np.arange(0.2, view.x_max, 0.1):                  # 10 cm grid
        r, _ = bev.to_pixel(x, 0)
        cv2.line(top, (0, int(r)), (top.shape[1], int(r)), (80, 80, 80), 1)
    along = np.array([np.cos(np.radians(heading)), np.sin(np.radians(heading))])
    for side in (-a.lane_width / 2, a.lane_width / 2):         # where the lines should be
        ends = [s * along + (side + centre) * normal for s in (0.0, 1.0)]
        (r0, c0), (r1, c1) = (bev.to_pixel(*e) for e in ends)
        cv2.line(top, (int(c0), int(r0)), (int(c1), int(r1)), (0, 255, 0), 1)
    top = cv2.resize(top, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
    cv2.imwrite(a.out + '_top.png', top)
    print(f'check images: {a.out}_lines.png, {a.out}_top.png (green: expected line centres)')


if __name__ == '__main__':
    main()
