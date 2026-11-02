"""Collect a labelled sign dataset in simulation (T08.1, sim only).

The robot is teleported (gz set_pose) onto the lane centreline: in front of every sign at
0.2-1.3 m (`per_sign` poses each) and at `random` other places (mostly no sign). For each pose
the camera image is saved together with the signs that are truly visible (sign_truth.py).
The images are then used offline to tune and score the sign detector (sign_eval).

  ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect gui:=false arrow:=left
  ros2 run autorace_missions sign_dataset --ros-args -p output:=~/autorace_ws/results/signs/left
"""
import json
import math
import os
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from autorace_missions.sign_truth import signs_from_world, visible_signs
import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
import yaml


class SignDataset(Node):

    def __init__(self):
        super().__init__('sign_dataset', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        sim = get_package_share_directory('autorace_sim')
        self.declare_parameters('', [
            ('world_file', '/tmp/autorace_2020_world.sdf'),
            ('templates', os.path.join(get_package_share_directory('autorace_missions'),
                                       'templates', 'sim', 'templates.yaml')),
            ('texture', os.path.join(sim, 'models', 'turtlebot3_autorace_2020', 'course',
                                     'materials', 'textures', 'course.png')),
            ('cameras', os.path.join(sim, 'config', 'cameras.yaml')),
            ('camera', 'pi_cam_rect'), ('model', 'burger_cam'), ('world', 'default'),
            ('output', '~/autorace_ws/results/signs/run'),
            ('per_sign', 25), ('random', 100), ('seed', 1), ('settle', 0.3),
            ('offset_std', 0.02), ('heading_std_deg', 5.0),
        ])
        self.p = lambda name: self.get_parameter(name).value
        with open(self.p('templates')) as f:
            plates = yaml.safe_load(f)['signs']
        with open(self.p('world_file')) as f:
            self.signs = signs_from_world(f.read(), plates)
        with open(self.p('cameras')) as f:
            cam = yaml.safe_load(f)[self.p('camera')]
        self.mount = {k: float(cam[k]) for k in ('x', 'y', 'z', 'pitch')}
        self.bridge = CvBridge()
        self.image = None
        self.info = None
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 1)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 1)

    def on_image(self, msg):
        self.image = msg

    def on_info(self, msg):
        self.info = msg

    def teleport(self, x, y, yaw):
        req = (f'name: "{self.p("model")}", position: {{x: {x}, y: {y}, z: 0.01}}, '
               f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
        out = subprocess.run(
            ['gz', 'service', '-s', f'/world/{self.p("world")}/set_pose', '--reqtype',
             'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', req],
            capture_output=True, text=True).stdout
        return 'true' in out

    def image_after(self, t0, timeout=10.0):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.image is not None and Time.from_msg(self.image.header.stamp) >= t0:
                return self.image
        return None

    def poses(self, truth, K, size, rng):
        """Lane-centre poses: per_sign in front of each sign, plus random ones."""
        pts, dirs = truth.centre_points, truth.centre_dirs
        yaws = np.arctan2(dirs[:, 1], dirs[:, 0])
        chosen = []
        for k, sign in enumerate(self.signs):
            good = [i for i in range(0, len(pts), 3)
                    if any(v[0] == sign[0] and 0.2 <= v[1] <= 1.3 for v in visible_signs(
                        [sign], (pts[i][0], pts[i][1], yaws[i]), K, size, self.mount))]
            if good:
                n = min(self.p('per_sign'), len(good))
                chosen += [(int(i), f'sign {sign[0]} #{k}') for i in rng.choice(good, n, False)]
        chosen += [(int(i), 'random') for i in rng.choice(len(pts), self.p('random'), False)]
        out = []
        for i, why in chosen:
            offset = rng.normal(0.0, self.p('offset_std'))
            yaw = yaws[i] + math.radians(rng.normal(0.0, self.p('heading_std_deg')))
            left = np.array([-dirs[i][1], dirs[i][0]])
            x, y = pts[i] + offset * left
            out.append((float(x), float(y), float(yaw), why))
        return out

    def run(self):
        from autorace_lane.track_truth import TrackTruth
        truth = TrackTruth(self.p('texture'))
        while (self.info is None or self.image is None) and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
        K = np.array(self.info.k).reshape(3, 3).tolist()
        size = (self.info.width, self.info.height)
        out = os.path.expanduser(self.p('output'))
        os.makedirs(os.path.join(out, 'images'), exist_ok=True)
        rows = []
        poses = self.poses(truth, K, size, np.random.default_rng(self.p('seed')))
        self.get_logger().info(f'{len(self.signs)} signs, {len(poses)} poses')
        # warm-up: the first image after spawning can still show the spawn pose
        self.teleport(*poses[0][:3])
        self.image_after(self.get_clock().now() + rclpy.duration.Duration(seconds=1.0))
        for k, (x, y, yaw, why) in enumerate(poses):
            if not self.teleport(x, y, yaw):
                continue
            t0 = self.get_clock().now() + rclpy.duration.Duration(seconds=self.p('settle'))
            msg = self.image_after(t0)
            if msg is None:
                continue
            name = f'{k:04d}.png'
            cv2.imwrite(os.path.join(out, 'images', name),
                        self.bridge.imgmsg_to_cv2(msg, 'bgr8'))
            # labelled up to 3 m: signs further than the scored range are "don't care"
            visible = visible_signs(self.signs, (x, y, yaw), K, size, self.mount,
                                    max_distance=3.0)
            rows.append({'image': name, 'x': x, 'y': y, 'yaw': yaw, 'why': why,
                         'signs': [dict(zip(('name', 'distance', 'u', 'v', 'w', 'h'), s))
                                   for s in visible]})
            if (k + 1) % 50 == 0:
                self.get_logger().info(f'{k + 1}/{len(poses)}')
        with open(os.path.join(out, 'labels.json'), 'w') as f:
            json.dump({'K': K, 'size': size, 'mount': self.mount, 'camera': self.p('camera'),
                       'world_signs': self.signs, 'rows': rows}, f, indent=1)
        self.get_logger().info(f'{len(rows)} images saved in {out}')


def main():
    rclpy.init()
    node = SignDataset()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
