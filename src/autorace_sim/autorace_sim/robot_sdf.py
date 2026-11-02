"""Build the simulated robot: the ROBOTIS burger_cam model with a chosen camera preset.

The stock burger_cam SDF is reused (body, wheels, lidar, diff drive). Only the camera sensor
is replaced, so that the simulated camera can match the real robot's camera.
"""
import math
import re

import yaml

SENSOR = re.compile(r'<sensor name="camera" type="[^"]*">.*?</sensor>', re.S)
LINK_POSE = re.compile(r'(<link name="camera_link">.*?)<pose>([^<]*)</pose>(\s*<sensor)', re.S)


def load_presets(path):
    with open(path) as f:
        return yaml.safe_load(f)


def horizontal_fov(cfg):
    """Horizontal field of view (rad) of a pinhole preset."""
    return 2.0 * math.atan2(cfg['width'] / 2.0, cfg['fx'])


def pinhole_sensor(cfg):
    return f"""<sensor name="camera" type="camera">
        <always_on>true</always_on>
        <visualize>true</visualize>
        <update_rate>{cfg['rate']}</update_rate>
        <topic>camera/image_raw</topic>
        <gz_frame_id>camera_rgb_optical_frame</gz_frame_id>
        <pose>0 0 0 0 {cfg['pitch']} 0</pose>
        <camera name="pi_cam">
          <camera_info_topic>camera/camera_info</camera_info_topic>
          <horizontal_fov>{horizontal_fov(cfg):.6f}</horizontal_fov>
          <image>
            <width>{cfg['width']}</width>
            <height>{cfg['height']}</height>
            <format>R8G8B8</format>
          </image>
          <clip>
            <near>0.03</near>
            <far>100</far>
          </clip>
          <lens>
            <intrinsics>
              <fx>{cfg['fx']}</fx>
              <fy>{cfg['fy']}</fy>
              <cx>{cfg['cx']}</cx>
              <cy>{cfg['cy']}</cy>
              <s>0</s>
            </intrinsics>
          </lens>
        </camera>
      </sensor>"""


GROUND_TRUTH = """
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_link_pose>false</publish_link_pose>
      <publish_model_pose>true</publish_model_pose>
      <publish_nested_model_pose>false</publish_nested_model_pose>
      <use_pose_vector_msg>false</use_pose_vector_msg>
      <update_frequency>30</update_frequency>
    </plugin>
"""


def add_ground_truth(sdf):
    """Publish the true model pose on gz topic /model/<name>/pose (evaluation only)."""
    head, sep, tail = sdf.rpartition('</model>')
    return head + GROUND_TRUTH + sep + tail


def build_robot_sdf(stock_sdf, cfg):
    """Stock burger_cam SDF text -> SDF text with the camera of preset cfg."""
    sdf = LINK_POSE.sub(
        lambda m: f"{m.group(1)}<pose>{cfg['x']} {cfg['y']} {cfg['z']} 0 0 0</pose>{m.group(3)}",
        stock_sdf, count=1)
    if cfg['type'] == 'stock':
        # keep the ROBOTIS sensor: only apply the pitch and use the same optical frame name
        def stock(m):
            sensor = m.group(0).replace('camera_rgb_frame', 'camera_rgb_optical_frame')
            return sensor.replace(
                '<always_on>', f"<pose>0 0 0 0 {cfg['pitch']} 0</pose>\n        <always_on>", 1)
        return SENSOR.sub(stock, sdf, count=1)
    if cfg['type'] == 'pinhole':
        return SENSOR.sub(lambda m: pinhole_sensor(cfg), sdf, count=1)
    raise ValueError(f"unknown camera type {cfg['type']!r}")
