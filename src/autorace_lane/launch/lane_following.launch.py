"""T06: lane following = lane detection + lane follower (pure pursuit).

  ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect           # first
  ros2 launch autorace_lane lane_following.launch.py                            # sim
  ros2 launch autorace_lane lane_following.launch.py profile:=sim_burger_cam
  ros2 launch autorace_lane lane_following.launch.py profile:=real              # lab robot
Options: v_max:=0.12 a_lat:=0.04 (curve speed) viewer:=false
         detector:=dl (Part II U-Net masks, model:=<file.onnx> threads:=8; default classic)
         drive:=false (detection only, the robot does not move)
Stop / resume: ros2 param set /lane_follower enabled false|true
"""
import os

from ament_index_python.packages import get_package_share_directory
from autorace_lane.launch_utils import (detector_arguments, detector_node,
                                        profile_parameters, PROFILES)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

SHARE = get_package_share_directory('autorace_lane')
# Real robot (2 Nov): the camera stream arrives ~0.6 s (0.5-0.8) after its stamp, while /odom
# and /scan arrive in 0.07 s, so it is delay, not clock skew. Trust the stamps (odometry moves
# old paths to where the robot is now) and accept old images as fresh.
# lookahead 0.32 (sim 0.28), 9 Nov: with 0.28 the robot came out of the S-bend before the
# tunnel too far left and turned into the tunnel panel; with 0.32 two clean laps.
REAL_FOLLOWER = {'max_clock_skew': 1.5, 'fresh_age': 0.9, 'memory_time': 1.5,
                 'lookahead': 0.32}


def nodes(context):
    cfg = context.launch_configurations
    sim = cfg['profile'] != 'real'
    actions = [detector_node(cfg, [os.path.join(SHARE, 'config', 'lane.yaml')]
                             + profile_parameters(cfg))]  # profile last: real.yaml wins
    if cfg['drive'] == 'true':
        actions.append(Node(
            package='autorace_lane', executable='lane_follower', output='screen',
            parameters=[os.path.join(SHARE, 'config', 'control.yaml'), {
                'use_sim_time': sim,
                'stamped': sim,                    # Jazzy sim: TwistStamped; Humble robot: Twist
                'v_max': float(cfg['v_max'])}]
            + ([] if sim else [REAL_FOLLOWER])
            + ([{'a_lat': float(cfg['a_lat'])}] if cfg['a_lat'] else [])))
    if cfg['viewer'] == 'true':
        actions.append(Node(package='rqt_image_view', executable='rqt_image_view',
                            arguments=['/lane/debug']))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='sim_pi_cam_rect', choices=PROFILES),
        DeclareLaunchArgument('calibration_file', default_value=''),
        DeclareLaunchArgument('drive', default_value='true'),
        DeclareLaunchArgument('v_max', default_value='0.12'),
        DeclareLaunchArgument('a_lat', default_value='',
                              description='curve lateral acceleration (default: control.yaml)'),
        DeclareLaunchArgument('viewer', default_value='true'),
        *detector_arguments(),
        OpaqueFunction(function=nodes),
    ])
