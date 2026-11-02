"""T08: lane following + missions (sign detector, mission manager).

  ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect           # first (sim)
  ros2 launch autorace_missions missions.launch.py                              # sim, all
  ros2 launch autorace_missions missions.launch.py missions:=parking,tunnel
  ros2 launch autorace_missions missions.launch.py profile:=real                # lab robot
`missions` overrides the list of the config file (missions_sim.yaml / missions_real.yaml).
In sim it must match the world (autorace_sim ... missions:=...).
Options of lane_following.launch.py are passed on: drive, v_max, a_lat, viewer.
"""
import os

from ament_index_python.packages import get_package_share_directory
from autorace_lane.launch_utils import PROFILES
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

SHARE = get_package_share_directory('autorace_missions')


def nodes(context):
    cfg = context.launch_configurations
    real = cfg['profile'] == 'real'
    config = os.path.join(SHARE, 'config', 'missions_real.yaml' if real else
                          'missions_sim.yaml')
    manager = [config]
    if cfg['missions']:
        manager.append({'missions': cfg['missions']})
    calibration = cfg['calibration_file']
    if real and not calibration:             # same default as autorace_lane (real profile)
        calibration = os.path.join(get_package_share_directory('autorace_lane'), 'config',
                                   'calibration', 'tb3_camera_800x600.yaml')
    lane = os.path.join(get_package_share_directory('autorace_lane'), 'launch',
                        'lane_following.launch.py')
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(lane), launch_arguments={
            k: cfg[k] for k in ('profile', 'calibration_file', 'drive', 'v_max', 'a_lat', 'viewer')
        }.items()),
        Node(package='autorace_missions', executable='sign_detector', output='screen',
             parameters=[config] + ([{'calibration_file': calibration}] if calibration
                                    else [])),
        Node(package='autorace_missions', executable='mission_manager', output='screen',
             parameters=manager),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='sim_pi_cam_rect', choices=PROFILES),
        DeclareLaunchArgument('missions', default_value='',
                              description='all | none | comma list (default: config file)'),
        DeclareLaunchArgument('calibration_file', default_value=''),
        DeclareLaunchArgument('drive', default_value='true'),
        DeclareLaunchArgument('v_max', default_value='0.12'),
        DeclareLaunchArgument('a_lat', default_value=''),
        DeclareLaunchArgument('viewer', default_value='true'),
        OpaqueFunction(function=nodes),
    ])
