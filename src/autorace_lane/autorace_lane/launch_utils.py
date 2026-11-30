"""Shared pieces of the launch files."""
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

PROFILES = ['sim_pi_cam_rect', 'sim_burger_cam', 'real']


def profile_parameters(cfg):
    """Parameter files and values of a camera profile (launch configurations cfg)."""
    share = get_package_share_directory('autorace_lane')
    params = [os.path.join(share, 'config', cfg['profile'] + '.yaml'), {
        # lab camera at 640x480 since 9 Nov (800x600 bags: calibration_file:= the 800x600 file)
        'calibration_file': cfg['calibration_file'] or os.path.join(
            share, 'config', 'calibration', 'tb3_camera_640x480.yaml')}]
    if cfg['profile'] == 'sim_burger_cam':
        params.append({'preset_file': os.path.join(
            get_package_share_directory('autorace_sim'), 'config', 'cameras.yaml')})
    return params


def detector_arguments():
    """detector:=classic (Part I colour masks) or dl (Part II U-Net, package autorace_dl)."""
    return [DeclareLaunchArgument('detector', default_value='classic', choices=['classic', 'dl']),
            DeclareLaunchArgument('model', default_value='',
                                  description='detector:=dl: ONNX file (default '
                                  '~/autorace_ws/models/lane_unet_512x192.onnx)'),
            DeclareLaunchArgument('threads', default_value='8',
                                  description='detector:=dl: CPU threads of the network')]


def detector_node(cfg, params):
    """Return the lane_detector node of the chosen detector (same name, topics, parameters)."""
    if cfg['detector'] == 'dl':
        extra = [{'threads': int(cfg['threads'])}]
        if cfg['model']:
            extra.append({'model_file': cfg['model']})
        return Node(package='autorace_dl', executable='lane_detector_dl', name='lane_detector',
                    output='screen', parameters=params + extra)
    return Node(package='autorace_lane', executable='lane_detector', output='screen',
                parameters=params)
