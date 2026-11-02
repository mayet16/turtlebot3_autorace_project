"""T04: bird's-eye view of the floor.

  ros2 launch autorace_lane birdseye.launch.py                          # sim, pi_cam_rect
  ros2 launch autorace_lane birdseye.launch.py profile:=sim_burger_cam
  ros2 launch autorace_lane birdseye.launch.py profile:=real
Start the simulation first with the matching camera, e.g.
  ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect
"""
from autorace_lane.launch_utils import profile_parameters, PROFILES
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def nodes(context):
    cfg = context.launch_configurations
    params = profile_parameters(cfg)
    actions = [Node(package='autorace_lane', executable='birdseye', output='screen',
                    parameters=params)]
    if cfg['viewer'] == 'true':
        actions.append(Node(package='rqt_image_view', executable='rqt_image_view',
                            arguments=['/birdseye/debug']))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='sim_pi_cam_rect',
                              choices=PROFILES),
        DeclareLaunchArgument('calibration_file', default_value=''),
        DeclareLaunchArgument('viewer', default_value='true'),
        OpaqueFunction(function=nodes),
    ])
