"""Lane detection benchmark against the ground truth of the simulated track (T05).

The robot is teleported to random poses along the lane, with a random sideways offset and
heading. For each pose, the next /lane message is compared with the true lane geometry
(track_truth.py). Results: one CSV row per pose, and a summary.

  # tab 1: simulation (headless is fine)
  ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect gui:=false
  # tab 2: detector
  ros2 launch autorace_lane lane_detection.launch.py viewer:=false
  # tab 3: benchmark
  ros2 run autorace_lane lane_benchmark --ros-args -p poses:=150 -p label:=pi_cam_rect
"""
import csv
import json
import math
import os
import subprocess
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from autorace_interfaces.msg import Lane
from autorace_lane.track_truth import TrackTruth
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time

STATUS = {0: 'none', 1: 'yellow', 2: 'white', 3: 'both'}


def yaw_quaternion(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


class Benchmark(Node):

    def __init__(self):
        super().__init__('lane_benchmark', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        texture = os.path.join(get_package_share_directory('autorace_sim'), 'models',
                               'turtlebot3_autorace_2020', 'course', 'materials', 'textures',
                               'course.png')
        self.declare_parameters('', [
            ('poses', 150), ('seed', 1), ('offset_std', 0.03), ('heading_std_deg', 10.0),
            ('settle', 0.6), ('model', 'burger_cam'), ('world', 'default'),
            ('output', '~/autorace_ws/results/lane_benchmark'), ('label', ''),
            ('texture', texture), ('save_debug', False),
            # poses_file: CSV with columns x, y, yaw (instead of random lane poses)
            # save_raw: camera image + camera model per pose, for offline tuning (lane_offline)
            ('poses_file', ''), ('save_raw', False),
        ])
        self.p = lambda name: self.get_parameter(name).value
        self.truth = TrackTruth(self.p('texture'))
        self.last_lane = None
        self.create_subscription(Lane, 'lane', self.on_lane, 10)
        self.last_debug = None
        if self.p('save_debug'):
            from cv_bridge import CvBridge
            from sensor_msgs.msg import Image
            self.bridge = CvBridge()
            self.create_subscription(Image, 'lane/debug', self.on_debug, 1)
        self.images = {}
        if self.p('save_raw'):
            from cv_bridge import CvBridge
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import CameraInfo, Image
            import tf2_ros
            self.bridge = CvBridge()
            self.camera_info = None
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            self.create_subscription(Image, '/camera/image_raw', self.on_image,
                                     qos_profile_sensor_data)
            self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info,
                                     qos_profile_sensor_data)

    def on_debug(self, msg):
        self.last_debug = msg

    def on_image(self, msg):
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.images[stamp] = msg
        while len(self.images) > 20:
            self.images.pop(next(iter(self.images)))

    def on_info(self, msg):
        self.camera_info = msg

    def raw_folder(self):
        return os.path.join(os.path.expanduser(self.p('output')),
                            (self.p('label') or 'run') + '_raw')

    def save_camera(self):
        """Write camera.yaml: K, D, size and the camera pose on the robot (from TF)."""
        while self.camera_info is None or not self.images:
            rclpy.spin_once(self, timeout_sec=0.1)
        frame = next(iter(self.images.values())).header.frame_id
        while True:
            try:
                tf = self.tf_buffer.lookup_transform('base_footprint', frame, Time())
                break
            except Exception:                      # noqa: B902 (TF not there yet)
                rclpy.spin_once(self, timeout_sec=0.1)
        q, t = tf.transform.rotation, tf.transform.translation
        info = self.camera_info
        os.makedirs(self.raw_folder(), exist_ok=True)
        with open(os.path.join(self.raw_folder(), 'camera.json'), 'w') as f:
            json.dump({'k': list(info.k), 'd': list(info.d), 'width': info.width,
                       'height': info.height, 'quaternion': [q.x, q.y, q.z, q.w],
                       'translation': [t.x, t.y, t.z]}, f, indent=1)

    def save_raw(self, lane, index):
        import cv2
        stamp = (lane.header.stamp.sec, lane.header.stamp.nanosec)
        end = time.time() + 2.0
        while stamp not in self.images and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if stamp in self.images:
            image = self.bridge.imgmsg_to_cv2(self.images[stamp], 'bgr8')
            cv2.imwrite(os.path.join(self.raw_folder(), f'{index:03d}.png'), image)

    def pose_list(self, rng):
        """(x, y, yaw) of the robot for each benchmark pose."""
        if self.p('poses_file'):
            with open(os.path.expanduser(self.p('poses_file'))) as f:
                return [(float(r['x']), float(r['y']), float(r['yaw'])) for r in csv.DictReader(f)]
        poses = []
        candidates = self.truth.benchmark_points()
        for i in rng.choice(candidates, self.p('poses'), replace=False):
            centre, direction = self.truth.centre_points[i], self.truth.centre_dirs[i]
            lane_yaw = math.atan2(direction[1], direction[0])
            offset = rng.normal(0.0, self.p('offset_std'))
            heading = math.radians(rng.normal(0.0, self.p('heading_std_deg')))
            left = np.array([-direction[1], direction[0]])
            x, y = centre - offset * left            # robot is `offset` to the RIGHT of centre
            poses.append((float(x), float(y), lane_yaw - heading))
        return poses

    def on_lane(self, msg):
        self.last_lane = msg

    def teleport(self, x, y, yaw):
        qz, qw = yaw_quaternion(yaw)
        request = (f'name: "{self.p("model")}", position: {{x: {x}, y: {y}, z: 0.01}}, '
                   f'orientation: {{z: {qz}, w: {qw}}}')
        result = subprocess.run(
            ['gz', 'service', '-s', f'/world/{self.p("world")}/set_pose',
             '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '2000', '--req', request], capture_output=True, text=True)
        return 'true' in result.stdout

    def wait_for_lane_after(self, t0, timeout=10.0):
        """Next lane message computed from an image taken at least `settle` s after t0."""
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            lane = self.last_lane
            if lane is not None and Time.from_msg(lane.header.stamp) >= t0:
                return lane
        return None

    def run(self):
        rng = np.random.default_rng(self.p('seed'))
        poses = self.pose_list(rng)
        self.get_logger().info(f'{len(poses)} poses; waiting for /lane ...')
        while self.last_lane is None and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
        if self.p('save_raw'):
            self.save_camera()
        rows = []
        for k, (x, y, yaw) in enumerate(poses):
            truth = self.truth.lane_at(x, y, yaw)
            if truth is None or not self.teleport(x, y, yaw):
                continue
            t0 = self.get_clock().now() + rclpy.duration.Duration(seconds=self.p('settle'))
            lane = self.wait_for_lane_after(t0)
            if lane is None:
                self.get_logger().warn('no lane message after teleport')
                continue
            row = score(self.truth, x, y, yaw, truth, lane_arrays(lane))
            rows.append(row)
            if self.p('save_debug'):
                self.save_debug(lane, len(rows), row)
            if self.p('save_raw'):
                self.save_raw(lane, len(rows))
            if (k + 1) % 25 == 0:
                self.get_logger().info(f'{k + 1} poses done')
        return rows

    def save_debug(self, lane, index, row):
        import cv2
        end = time.time() + 2.0
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.last_debug is not None and self.last_debug.header.stamp == lane.header.stamp:
                break
        if self.last_debug is None:
            return
        image = self.bridge.imgmsg_to_cv2(self.last_debug, 'bgr8')
        text = (f"at robot: truth {100 * row['true_offset']:+.1f} cm "
                f"{math.degrees(row['true_heading']):+.0f} deg, error "
                f"{100 * row['offset_error']:+.1f} cm {row['heading_error_deg']:+.0f} deg   "
                f"path {100 * row['centre_error']:.1f} cm {row['direction_error_deg']:.0f} deg")
        cv2.putText(image, text, (6, image.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 0, 0), 3)
        cv2.putText(image, text, (6, image.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 200, 255), 1)
        folder = os.path.join(os.path.expanduser(self.p('output')),
                              (self.p('label') or 'run') + '_debug')
        os.makedirs(folder, exist_ok=True)
        cv2.imwrite(os.path.join(folder, f'{index:03d}.png'), image)


def points_array(points):
    return np.array([[q.x, q.y] for q in points]) if len(points) else None


def lane_arrays(lane):
    """Lane message -> plain lane (arrays), as LaneDetector.detect returns it."""
    return SimpleNamespace(status=lane.status, confidence=lane.confidence,
                           lateral_offset=lane.lateral_offset, heading_error=lane.heading_error,
                           curvature=lane.curvature, lane_width=lane.lane_width,
                           centre=points_array(lane.centre), yellow=points_array(lane.left),
                           white=points_array(lane.right))


def to_world(p, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]], axis=1)


def score(truth, x, y, yaw, true_lane, r):
    """One benchmark row: detected lane r (robot frame arrays) against the track truth."""
    row = {'x': x, 'y': y, 'yaw': yaw, 'true_offset': true_lane[0],
           'true_heading': true_lane[1], 'status': STATUS[int(r.status)],
           'confidence': float(r.confidence), 'offset': float(r.lateral_offset),
           'heading': float(r.heading_error), 'curvature': float(r.curvature),
           'lane_width': float(r.lane_width)}
    row['offset_error'] = row['offset'] - row['true_offset']
    row['heading_error_deg'] = math.degrees(
        (row['heading'] - row['true_heading'] + math.pi) % (2 * math.pi) - math.pi)
    # line accuracy: distance of the detected line points to the true lines (world)
    for name, points in (('yellow', r.yellow), ('white', r.white)):
        if points is not None and len(points):
            d = truth.line_distance(name, to_world(points, x, y, yaw))
            row[name + '_on_line'] = float(np.mean(d < 0.02))
        else:
            row[name + '_on_line'] = float('nan')
    # centre path: mean distance to the true centreline, what the controller follows
    if r.centre is not None and len(r.centre) >= 2:
        world = to_world(r.centre, x, y, yaw)
        row['centre_error'] = float(np.mean(truth.line_distance('centre', world)))
        # direction of the detected path vs the true lane direction at the same places
        step = np.gradient(world, axis=0)
        angle = np.arctan2(step[:, 1], step[:, 0])
        true = truth.direction_at(world)
        diff = (angle - np.arctan2(true[:, 1], true[:, 0]) + np.pi) % (2 * np.pi) - np.pi
        row['direction_error_deg'] = float(np.degrees(np.mean(np.abs(diff))))
        row['centre_length'] = 0.02 * len(r.centre)
    else:
        row['centre_error'] = row['direction_error_deg'] = float('nan')
        row['centre_length'] = 0.0
    return row


def summarise(rows):
    found = [r for r in rows if r['status'] != 'none' and not math.isnan(r['centre_error'])]
    centre = np.array([r['centre_error'] for r in found])
    direction = np.array([r['direction_error_deg'] for r in found])
    off = np.array([abs(r['offset_error']) for r in found])
    head = np.array([abs(r['heading_error_deg']) for r in found])
    good = int(np.sum((centre < 0.03) & (direction < 10))) if len(found) else 0
    within = int(np.sum((centre < 0.05) & (direction < 15))) if len(found) else 0
    on_line = [r[k] for r in found for k in ('yellow_on_line', 'white_on_line')
               if not math.isnan(r[k])]
    return {
        'poses': len(rows),
        'lane_found_pct': 100.0 * len(found) / max(len(rows), 1),
        # found, centre path on average within 3 cm and 10 deg of the true centreline
        'good_pct': 100.0 * good / max(len(rows), 1),
        'within_5cm_15deg_pct': 100.0 * within / max(len(rows), 1),
        # path more than 10 cm from the true centre on average: another lane or road was taken
        'wrong_lane_pct': 100.0 * int(np.sum(centre > 0.10)) / max(len(rows), 1),
        'centre_error_median_cm': 100 * float(np.median(centre)) if len(centre) else None,
        'direction_error_median_deg': float(np.median(direction)) if len(direction) else None,
        'status_counts': {s: sum(r['status'] == s for r in rows) for s in STATUS.values()},
        'centre_error_mean_cm': 100 * float(centre.mean()) if len(centre) else None,
        'centre_error_p95_cm': 100 * float(np.percentile(centre, 95)) if len(centre) else None,
        'direction_error_mean_deg': float(direction.mean()) if len(direction) else None,
        'centre_length_mean_m': float(np.mean([r['centre_length'] for r in found]))
        if found else None,
        'line_points_on_true_line_pct': 100 * float(np.mean(on_line)) if on_line else None,
        # extrapolated to the robot (x = 0), outside the camera view: informative only
        'at_robot': {
            'offset_mae_cm': 100 * float(off.mean()) if len(off) else None,
            'heading_mae_deg': float(head.mean()) if len(head) else None},
    }


def main():
    rclpy.init()
    node = Benchmark()
    try:
        rows = node.run()
        summary = summarise(rows)
        out = os.path.expanduser(node.p('output'))
        os.makedirs(out, exist_ok=True)
        label = node.p('label') or 'run'
        if rows:
            with open(os.path.join(out, label + '.csv'), 'w', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
        with open(os.path.join(out, label + '_summary.json'), 'w') as f:
            json.dump(summary, f, indent=2)
        print(json.dumps(summary, indent=2))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
