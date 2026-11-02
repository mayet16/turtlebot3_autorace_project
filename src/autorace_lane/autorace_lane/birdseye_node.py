"""T04: bird's-eye view of the floor in front of the robot.

Subscribes to the camera image, and publishes:
  /birdseye/image  sensor_msgs/Image  metric top view (bgr8), layout in birdseye.py
  /birdseye/debug  sensor_msgs/Image  camera image with the viewed floor area outlined, next to
                                      the top view with a 10 cm grid

Camera model (parameter camera_model):
  camera_info  pinhole K + D from camera_info_topic (sim pi_cam_rect; any calibrated camera)
  file         pinhole K + D from calibration_file (real robot, ROS camera_info YAML)
  preset       a preset of autorace_sim/config/cameras.yaml (sim burger_cam wide-angle lens)
Camera pose (parameter pose_source):
  tf           base_frame -> camera_frame (default: the frame of the images)
  params       mount_x / mount_y / mount_z / mount_pitch (real robot until its TF exists)

The map is rebuilt when a view or mount parameter changes, for example in the lab:
  ros2 param set /birdseye mount_pitch 0.35
"""
from autorace_lane.birdseye import BirdsEye, mount_pose, quaternion_matrix, View
from autorace_lane.camera_models import from_preset, Pinhole
import cv2
from cv_bridge import CvBridge
import numpy as np
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
import tf2_ros
import yaml

REBUILD = {'x_min', 'x_max', 'y_half', 'resolution',
           'mount_x', 'mount_y', 'mount_z', 'mount_pitch'}


class BirdsEyeNode(Node):

    def __init__(self, name='birdseye'):
        super().__init__(name)
        self.declare_parameters('', [
            ('image_topic', '/camera/image_raw'),
            ('compressed', False),
            ('camera_model', 'camera_info'),
            ('camera_info_topic', '/camera/camera_info'),
            ('calibration_file', ''),
            ('preset_file', ''),
            ('preset_name', 'burger_cam'),
            ('pose_source', 'tf'),
            ('base_frame', 'base_footprint'),
            ('camera_frame', ''),
            ('mount_x', 0.076), ('mount_y', 0.0), ('mount_z', 0.093), ('mount_pitch', 0.0),
            ('x_min', 0.10), ('x_max', 0.80), ('y_half', 0.40), ('resolution', 0.005),
            ('publish_debug', True),
        ])
        self.p = lambda name: self.get_parameter(name).value
        self.bridge = CvBridge()
        self.camera = self.load_camera()
        self.birdseye = None
        self.add_on_set_parameters_callback(self.on_parameters)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        if self.p('camera_model') == 'camera_info':
            self.create_subscription(CameraInfo, self.p('camera_info_topic'), self.on_camera_info,
                                     qos_profile_sensor_data)
        image_type = CompressedImage if self.p('compressed') else Image
        self.create_subscription(image_type, self.p('image_topic'), self.on_image,
                                 qos_profile_sensor_data)
        self.image_pub = self.create_publisher(Image, 'birdseye/image', 1)
        self.debug_pub = self.create_publisher(Image, 'birdseye/debug', 1)

    # camera model and pose
    def load_camera(self):
        model = self.p('camera_model')
        if model == 'file':
            with open(self.p('calibration_file')) as f:
                c = yaml.safe_load(f)
            return Pinhole(c['camera_matrix']['data'], c['distortion_coefficients']['data'],
                           c['image_width'], c['image_height'])
        if model == 'preset':
            with open(self.p('preset_file')) as f:
                return from_preset(yaml.safe_load(f)[self.p('preset_name')])
        return None   # camera_info: set by on_camera_info

    def on_camera_info(self, msg):
        camera = Pinhole.from_camera_info(msg)
        if (self.camera is None or not np.allclose(camera.k, self.camera.k)
                or not np.allclose(camera.d, self.camera.d)):
            self.camera = camera
            self.birdseye = None

    def camera_pose(self, image_frame):
        if self.p('pose_source') == 'params':
            return mount_pose(self.p('mount_x'), self.p('mount_y'), self.p('mount_z'),
                              self.p('mount_pitch'))
        frame = self.p('camera_frame') or image_frame
        try:
            tf = self.tf_buffer.lookup_transform(self.p('base_frame'), frame, Time(),
                                                 timeout=Duration(seconds=0.0))
        except tf2_ros.TransformException as error:
            self.get_logger().warn(f'waiting for TF {self.p("base_frame")} -> {frame}: {error}',
                                   throttle_duration_sec=5.0)
            return None
        q, t = tf.transform.rotation, tf.transform.translation
        return quaternion_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])

    def on_parameters(self, params):
        if any(p.name in REBUILD for p in params):
            self.birdseye = None     # rebuilt with the new values on the next image
        return SetParametersResult(successful=True)

    # images
    def on_image(self, msg):
        if self.p('compressed'):
            image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        else:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self.camera is None:
            return
        size = (image.shape[1], image.shape[0])
        if size != (self.camera.width, self.camera.height) and \
                abs(size[0] * self.camera.height - size[1] * self.camera.width) <= size[1]:
            # same 4:3 view at another resolution (e.g. camera started at 400x300 to cut the
            # Wi-Fi delay): scale the calibration. Check with tools/mount_check.py that the
            # camera scales the whole view and does not crop it.
            self.get_logger().warn(
                f'image {size[0]}x{size[1]}, calibration {self.camera.width}x'
                f'{self.camera.height}: calibration scaled to the image size')
            self.camera = self.camera.scaled(*size)
            self.birdseye = None
        if size != (self.camera.width, self.camera.height):
            self.get_logger().error(
                f'image {image.shape[1]}x{image.shape[0]} does not match the camera model '
                f'{self.camera.width}x{self.camera.height}', throttle_duration_sec=5.0)
            return
        if self.birdseye is None:
            pose = self.camera_pose(msg.header.frame_id)
            if pose is None:
                return
            view = View(self.p('x_min'), self.p('x_max'), self.p('y_half'), self.p('resolution'))
            self.birdseye = BirdsEye(self.camera, *pose, view)
            self.get_logger().info(
                f"bird's-eye map {view.shape[1]}x{view.shape[0]} px "
                f'({view.x_min:.2f}-{view.x_max:.2f} m ahead, +-{view.y_half:.2f} m), '
                f'{100 * self.birdseye.coverage:.0f}% of the floor area visible')

        self.on_top_view(self.birdseye.warp(image), image, msg.header.stamp)

    def on_top_view(self, top, image, stamp):
        """Publish the top view (the lane detector overrides this)."""
        out = self.bridge.cv2_to_imgmsg(top, encoding='bgr8')
        out.header.stamp = stamp
        out.header.frame_id = self.p('base_frame')
        self.image_pub.publish(out)
        if self.p('publish_debug') and self.debug_pub.get_subscription_count():
            debug = self.bridge.cv2_to_imgmsg(self.debug_image(image, top), encoding='bgr8')
            debug.header = out.header
            self.debug_pub.publish(debug)

    def debug_image(self, image, top, grid=True):
        """Camera image with the viewed floor outlined, next to the top view (scaled x2).

        grid=False: top is used as given (already drawn, possibly several views side by side).
        """
        camera = image.copy()
        outline = self.birdseye.footprint().astype(np.int32)
        cv2.polylines(camera, [outline], True, (0, 0, 255), 1, cv2.LINE_AA)
        if grid:
            top = top.copy()
            top[~self.birdseye.valid] = (40, 40, 40)
            self.draw_grid(top)
        top = cv2.resize(top, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        scale = top.shape[0] / camera.shape[0]
        camera = cv2.resize(camera, (int(camera.shape[1] * scale), top.shape[0]))
        return np.hstack([camera, top])

    def draw_grid(self, top):
        """10 cm grid with the distance ahead written on the rows."""
        v = self.birdseye.view
        for x in np.arange(np.ceil(v.x_min * 10) / 10, v.x_max, 0.1):
            row = int(round(self.birdseye.to_pixel(x, 0.0)[0]))
            cv2.line(top, (0, row), (top.shape[1], row), (0, 110, 0), 1)
            cv2.putText(top, f'{x:.1f}', (2, row - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.3,
                        (0, 200, 0), 1)
        for y in np.arange(-np.floor(v.y_half * 10) / 10, v.y_half + 1e-9, 0.1):
            col = int(round(self.birdseye.to_pixel(0.0, y)[1]))
            cv2.line(top, (col, 0), (col, top.shape[0]), (0, 110, 0), 1)


def main():
    rclpy.init()
    node = BirdsEyeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
