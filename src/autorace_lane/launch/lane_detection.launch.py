"""T05: lane detection (camera -> bird's-eye view -> lane).

  ros2 launch autorace_lane lane_detection.launch.py                          # sim, pi_cam_rect
  ros2 launch autorace_lane lane_detection.launch.py profile:=sim_burger_cam
  ros2 launch autorace_lane lane_detection.launch.py profile:=real
  ros2 launch autorace_lane lane_detection.launch.py profile:=real detector:=dl   # Part II U-Net
Start the simulation first with the matching camera, e.g.
  ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect
Outputs: /lane (autorace_interfaces/Lane), /lane/path, /lane/debug (shown in the viewer).
"""
import os

from ament_index_python.packages import get_package_share_directory
from autorace_lane.launch_utils import (detector_arguments, detector_node,
                                        profile_parameters, PROFILES)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

SHARE = get_package_share_directory('autorace_lane')


def nodes(context):
    cfg = context.launch_configurations
    # profile last: config/real.yaml overrides lane.yaml
    params = [os.path.join(SHARE, 'config', 'lane.yaml')] + profile_parameters(cfg)
    actions = [detector_node(cfg, params)]
    if cfg['viewer'] == 'true':
        actions.append(Node(package='rqt_image_view', executable='rqt_image_view',
                            arguments=['/lane/debug']))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='sim_pi_cam_rect',
                              choices=PROFILES),
        DeclareLaunchArgument('calibration_file', default_value=''),
        DeclareLaunchArgument('viewer', default_value='true'),
        *detector_arguments(),
        OpaqueFunction(function=nodes),
    ])
