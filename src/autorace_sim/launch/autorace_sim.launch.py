"""AutoRace 2020 track in Gazebo Harmonic (ROS 2 Jazzy) with a TB3 Burger + camera.

  ros2 launch autorace_sim autorace_sim.launch.py
  ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect rviz:=true
  ros2 launch autorace_sim autorace_sim.launch.py gui:=false x:=0.8 y:=-1.747 yaw:=0.0
  ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect pitch:=0.35
  ros2 launch autorace_sim autorace_sim.launch.py missions:=none       # lanes only (Part I tests)
  ros2 launch autorace_sim autorace_sim.launch.py missions:=traffic_light,parking parking:=right

camera: a preset of config/cameras.yaml
  burger_cam   ROBOTIS wide-angle lens (its images carry the gz frame id
               burger_cam/camera_link/camera: Harmonic ignores gz_frame_id for wide-angle cameras)
  pi_cam_rect  the lab robot camera after rectification (frame camera_rgb_optical_frame)
Topics: /camera/image_raw, /camera/camera_info, /scan, /odom, /tf,
/cmd_vel (geometry_msgs/TwistStamped on Jazzy), /ground_truth/pose (true pose, evaluation only).

missions: all (default) | none | a comma list of traffic_light, intersection, construction,
  parking, level_crossing, tunnel. A switched-off mission has no objects in the world. When a
  mission is on, the mission_world node runs the traffic light and the level-crossing bar and
  publishes /mission_world/state and /mission_world/events (see autorace_sim/missions.py).
arrow: left | right | random (default) - the arrow sign at the intersection fork
parking: left | right | random (default) - the slot with the parked robot
light_offset, bar_offset: phase of the light / bar cycle in s (default -1 = random)
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from autorace_sim.missions import choose, mission_world, parse_missions
from autorace_sim.robot_sdf import add_ground_truth, build_robot_sdf, load_presets
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = get_package_share_directory('autorace_sim')
TB3_GAZEBO = get_package_share_directory('turtlebot3_gazebo')


def robot_nodes(context):
    preset = context.launch_configurations['camera']
    cfg = load_presets(os.path.join(SHARE, 'config', 'cameras.yaml'))[preset]
    if context.launch_configurations['pitch']:
        cfg['pitch'] = float(context.launch_configurations['pitch'])   # override the preset
    with open(os.path.join(TB3_GAZEBO, 'models', 'turtlebot3_burger_cam', 'model.sdf')) as f:
        robot_sdf = add_ground_truth(build_robot_sdf(f.read(), cfg))
    arg = context.launch_configurations
    return [
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'burger_cam', '-string', robot_sdf,
                        '-x', arg['x'], '-y', arg['y'], '-z', '0.01', '-Y', arg['yaw']]),
        # camera frames (the burger URDF has none): mount pose, then the optical frame
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_mount_tf',
             arguments=['--x', str(cfg['x']), '--y', str(cfg['y']), '--z', str(cfg['z']),
                        '--pitch', str(cfg['pitch']),
                        '--frame-id', 'base_footprint', '--child-frame-id', 'camera_link']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_optical_tf',
             arguments=['--roll', '-1.5707963', '--yaw', '-1.5707963',
                        '--frame-id', 'camera_link',
                        '--child-frame-id', 'camera_rgb_optical_frame']),
    ]


def missions_world(context):
    """Write the world with the chosen missions, then Gazebo and the mission referee."""
    arg = context.launch_configurations
    missions = parse_missions(arg['missions'])
    arrow = choose(arg['arrow'], ('left', 'right'))
    parked = choose(arg['parking'], ('left', 'right'))
    with open(os.path.join(SHARE, 'worlds', 'autorace_2020.sdf')) as f:
        text = mission_world(f.read(), missions, arrow, parked)
    world = os.path.join(tempfile.gettempdir(),
                         f"autorace_2020_{os.environ.get('GZ_PARTITION', 'world')}.sdf")
    with open(world, 'w') as f:
        f.write(text)

    gz_sim = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    if arg['gui'] == 'true':
        gz_args = '-r -v2 ' + world
    else:
        gz_args = '-r -s -v2 --headless-rendering ' + world
    actions = [IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_sim), launch_arguments={
        'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())]
    if missions:
        actions.append(Node(
            package='autorace_sim', executable='mission_world', output='screen',
            parameters=[{'missions': ','.join(missions), 'world_file': world,
                         'models_dir': os.path.join(SHARE, 'models', 'turtlebot3_autorace_2020'),
                         'arrow': arrow, 'parked_slot': parked,
                         'light_offset': float(arg['light_offset']),
                         'bar_offset': float(arg['bar_offset'])}]))
    return actions


def generate_launch_description():
    # no burger_cam URDF on Jazzy: the burger one gives the base / wheel / lidar frames
    with open(os.path.join(get_package_share_directory('turtlebot3_description'),
                           'urdf', 'turtlebot3_burger.urdf')) as f:
        robot_description = f.read()

    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='burger_cam',
                              choices=list(load_presets(
                                  os.path.join(SHARE, 'config', 'cameras.yaml')))),
        DeclareLaunchArgument('pitch', default_value='',
                              description='camera tilt (rad, > 0 = down); default: preset'),
        DeclareLaunchArgument('x', default_value='0.8'),
        DeclareLaunchArgument('y', default_value='-1.747'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('missions', default_value='all',
                              description='all | none | comma list, e.g. traffic_light,tunnel'),
        DeclareLaunchArgument('arrow', default_value='random', choices=['left', 'right', 'random'],
                              description='arrow sign at the intersection'),
        DeclareLaunchArgument('parking', default_value='random',
                              choices=['left', 'right', 'random'],
                              description='parking slot with the parked robot'),
        DeclareLaunchArgument('light_offset', default_value='-1.0',
                              description='traffic light phase (s), < 0: random'),
        DeclareLaunchArgument('bar_offset', default_value='-1.0',
                              description='level-crossing bar phase (s), < 0: random'),

        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(SHARE, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(TB3_GAZEBO, 'models')),

        OpaqueFunction(function=missions_world),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': robot_description}]),
        OpaqueFunction(function=robot_nodes),

        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['--ros-args', '-p', 'config_file:=' + os.path.join(
                 TB3_GAZEBO, 'params', 'turtlebot3_burger_cam_bridge.yaml')]),
        # true robot pose, for evaluation only (the robot itself never uses it)
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='ground_truth_bridge',
             arguments=['/model/burger_cam/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose'],
             remappings=[('/model/burger_cam/pose', '/ground_truth/pose')]),
        Node(package='ros_gz_image', executable='image_bridge', arguments=['/camera/image_raw'],
             parameters=[{'use_sim_time': True}]),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(SHARE, 'rviz', 'autorace_sim.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
