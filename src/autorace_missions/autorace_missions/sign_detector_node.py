"""T08.1/T08.2: traffic sign and traffic light detector node (signs.py, traffic_light.py).

Subscribed: image_topic (sensor_msgs/Image, or CompressedImage with compressed:=true),
            camera_info_topic (for the distance), or calibration_file (real robot)
Published:  signs          autorace_interfaces/SignArray     every processed image
            traffic_light  autorace_interfaces/TrafficLight  every processed image ('' = none)
            The level crossing bar (level_crossing.py) is added to the signs as 'bar_down' or
            'bar_up' (T08.6).
            signs/debug    sensor_msgs/Image                 image with the detections drawn

Templates: `templates` is a folder with <sign>.png + templates.yaml (plate sizes); 'sim' (the
ROBOTIS sign textures) or an absolute path (photos of the arena signs, T10).
Parameters of signs.SignParams can be changed while running, e.g.
  ros2 param set /sign_detector min_score 0.6
"""
from dataclasses import fields
import os
import time

from ament_index_python.packages import get_package_share_directory
from autorace_interfaces.msg import Sign, SignArray, TrafficLight
from autorace_missions.level_crossing import detect_bar, draw_bar
from autorace_missions.signs import draw, load_templates, SignDetector, SignParams
from autorace_missions.traffic_light import detect_light, draw_light, LightParams
import cv2
from cv_bridge import CvBridge
import numpy as np
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
import yaml


class SignDetectorNode(Node):

    def __init__(self):
        super().__init__('sign_detector')
        self.declare_parameters('', [
            ('image_topic', '/camera/image_raw'), ('compressed', False),
            ('camera_info_topic', '/camera/camera_info'), ('calibration_file', ''),
            ('templates', 'sim'), ('max_rate', 10.0), ('debug', True),
            ('traffic_light', True), ('level_crossing', True),
        ] + [(f.name, f.default) for f in fields(SignParams)])
        self.p = lambda name: self.get_parameter(name).value
        folder = self.p('templates')
        if not os.path.isabs(folder):
            folder = os.path.join(get_package_share_directory('autorace_missions'),
                                  'templates', folder)
        templates, sizes = load_templates(folder)
        self.detector = SignDetector(templates, sizes, self.sign_params())
        self.add_on_set_parameters_callback(self.on_parameters)
        self.bridge = CvBridge()
        self.K = None
        if self.p('calibration_file'):
            with open(self.p('calibration_file')) as f:
                self.K = np.array(yaml.safe_load(f)['camera_matrix']['data']).reshape(3, 3)
        else:
            self.create_subscription(CameraInfo, self.p('camera_info_topic'), self.on_info, 1)
        image_type = CompressedImage if self.p('compressed') else Image
        self.create_subscription(image_type, self.p('image_topic'), self.on_image,
                                 qos_profile_sensor_data)
        self.signs_pub = self.create_publisher(SignArray, 'signs', 10)
        self.light_pub = self.create_publisher(TrafficLight, 'traffic_light', 10)
        self.light_params = LightParams()
        self.debug_pub = self.create_publisher(Image, 'signs/debug', 1)
        self.next_time = 0.0
        self.times = []

    def sign_params(self):
        return SignParams(**{f.name: self.p(f.name) for f in fields(SignParams)})

    def on_parameters(self, params):
        names = {f.name for f in fields(SignParams)}
        if any(p.name in names for p in params):
            values = self.detector.p.__dict__.copy()
            values.update({p.name: p.value for p in params if p.name in names})
            self.detector.p = SignParams(**values)
            self.detector._sift = None
        return SetParametersResult(successful=True)

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)

    def on_image(self, msg):
        now = time.monotonic()
        if now < self.next_time:
            return
        self.next_time = now + 1.0 / self.p('max_rate')
        if self.p('compressed'):
            image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        else:
            image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        t0 = time.perf_counter()
        found = self.detector.detect(image, self.K)
        self.times.append(time.perf_counter() - t0)
        if len(self.times) == 100:
            self.get_logger().info(f'sign detection: {1000 * np.median(self.times):.1f} ms/frame')
            self.times = []
        out = SignArray(header=msg.header)
        for d in found:
            x, y, w, h = d.box
            out.signs.append(Sign(name=d.name, score=float(d.score), x=int(x), y=int(y),
                                  width=int(w), height=int(h), distance=float(d.distance),
                                  bearing=float(d.bearing)))
        bar = detect_bar(image, self.K) if self.p('level_crossing') else None
        if bar is not None:
            x, y, w, h = bar.box
            out.signs.append(Sign(name='bar_' + bar.state, score=1.0, x=x, y=y, width=w,
                                  height=h, distance=float(bar.distance),
                                  bearing=float(bar.bearing)))
        self.signs_pub.publish(out)
        light = detect_light(image, self.K, self.light_params) if self.p('traffic_light') \
            else None
        msg_light = TrafficLight(header=msg.header)
        if light is not None:
            x, y, w, h = light.box
            msg_light.colour, msg_light.x, msg_light.y = light.colour, int(x), int(y)
            msg_light.width, msg_light.height = int(w), int(h)
            msg_light.distance, msg_light.bearing = float(light.distance), float(light.bearing)
        self.light_pub.publish(msg_light)
        if self.p('debug') and self.debug_pub.get_subscription_count():
            debug = draw_bar(draw_light(draw(image, found), light), bar)
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, 'bgr8', header=msg.header))


def main():
    rclpy.init()
    node = SignDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
