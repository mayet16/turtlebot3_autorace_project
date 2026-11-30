"""T05: lane detector node: camera image -> bird's-eye view -> lane (classic method).

It extends the birdseye node (same camera model, camera pose and view parameters) and runs
detection.py on each top view.

Published:
  lane          autorace_interfaces/Lane  offset, heading, curvature, confidence, line points
  lane/path     nav_msgs/Path             lane centre (for RViz)
  lane/debug    sensor_msgs/Image         camera | top view with lines and centre | masks
All detection parameters can be changed while running, e.g.
  ros2 param set /lane_detector white_contrast 40
  ros2 param set /lane_detector mask_mode hsv
"""
from dataclasses import fields
import time

from autorace_interfaces.msg import Lane
from autorace_lane.birdseye_node import BirdsEyeNode
from autorace_lane.detection import BOTH, LaneDetector, LaneParams, NONE
import cv2
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
import numpy as np
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image

STATUS_TEXT = {0: 'none', 1: 'yellow only', 2: 'white only', 3: 'both'}


def points_msg(path):
    if path is None:
        return []
    return [Point(x=float(x), y=float(y), z=0.0) for x, y in path]


class LaneDetectorNode(BirdsEyeNode):

    def __init__(self):
        super().__init__('lane_detector')
        for f in fields(LaneParams):
            value = f.default
            self.declare_parameter(f.name, list(value) if isinstance(value, tuple) else value)
        self.params = self.read_lane_params()
        self.detector = None
        self.add_on_set_parameters_callback(self.on_lane_parameters)
        self.lane_pub = self.create_publisher(Lane, 'lane', 10)
        self.path_pub = self.create_publisher(Path, 'lane/path', 10)
        self.lane_debug_pub = self.create_publisher(Image, 'lane/debug', 1)
        self.timing = []

    def read_lane_params(self):
        values = {}
        for f in fields(LaneParams):
            value = self.get_parameter(f.name).value
            values[f.name] = tuple(value) if isinstance(f.default, tuple) else value
        return LaneParams(**values)

    def on_lane_parameters(self, params):
        names = {f.name for f in fields(LaneParams)}
        changed = {p.name: p.value for p in params if p.name in names}
        if changed:
            values = self.params.__dict__.copy()
            for name, value in changed.items():
                values[name] = tuple(value) if isinstance(values[name], tuple) else value
            self.params = LaneParams(**values)
            if self.detector is not None:
                self.detector.p = self.params
        return SetParametersResult(successful=True)

    def on_top_view(self, top, image, stamp):
        if self.detector is None or self.detector.bev is not self.birdseye:
            self.detector = LaneDetector(self.birdseye, self.params)   # new map: new detector
        start = time.perf_counter()
        r = self.detector.detect(top, self.line_masks(top, image))
        self.timing.append(time.perf_counter() - start)
        if len(self.timing) == 100:
            self.get_logger().info(f'detection: {1000 * np.mean(self.timing):.1f} ms/frame')
            self.timing = []

        msg = Lane()
        msg.header.stamp = stamp
        msg.header.frame_id = self.p('base_frame')
        msg.status = r.status
        msg.confidence = float(r.confidence)
        msg.lateral_offset = float(r.lateral_offset)
        msg.heading_error = float(r.heading_error)
        msg.curvature = float(r.curvature)
        msg.lane_width = float(r.lane_width)
        msg.centre = points_msg(r.centre)
        msg.left = points_msg(r.yellow)
        msg.right = points_msg(r.white)
        self.lane_pub.publish(msg)

        path = Path(header=msg.header)
        for p in msg.centre:
            pose = PoseStamped(header=msg.header)
            pose.pose.position = p
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)

        if self.p('publish_debug') and self.lane_debug_pub.get_subscription_count():
            self.publish_lane_debug(top, image, r, msg)

    def line_masks(self, top, image):
        """White / yellow masks in the top view; None = the classic colour masks of detection.py.

        The Part II node (autorace_dl lane_detector_dl) overrides this with the U-Net masks.
        """
        return None

    def publish_lane_debug(self, top, image, r, msg):
        drawn = self.detector.draw(top, r)
        drawn[~self.birdseye.valid] = (40, 40, 40)
        self.draw_grid(drawn)
        masks = np.zeros_like(top)
        masks[r.masks['yellow'] > 0] = (0, 255, 255)
        masks[r.masks['white'] > 0] = (255, 255, 255)
        masks[~self.birdseye.valid] = (40, 40, 40)
        debug = self.debug_image(image, np.hstack([drawn, masks]), grid=False)
        text = f'{STATUS_TEXT[r.status]}  conf {r.confidence:.2f}'
        if r.status != NONE:
            text += (f'  offset {100 * r.lateral_offset:+.1f} cm  heading '
                     f'{np.degrees(r.heading_error):+.0f} deg  curv {r.curvature:+.2f} 1/m')
        if r.status == BOTH and np.isfinite(r.lane_width):
            text += f'  width {100 * r.lane_width:.1f} cm'
        cv2.putText(debug, text, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
        cv2.putText(debug, text, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
        out = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
        out.header = msg.header
        self.lane_debug_pub.publish(out)


def main():
    rclpy.init()
    node = LaneDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
