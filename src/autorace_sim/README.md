# autorace_sim (T03)

The ROBOTIS AutoRace 2020 track for **Gazebo Harmonic / ROS 2 Jazzy**, with a TB3 Burger whose
camera can be switched between presets. This package is for the laptop only. On the lab PC
(Humble) we use the official `turtlebot3_autorace` world in Gazebo Classic.

```bash
ros2 launch autorace_sim autorace_sim.launch.py                         # ROBOTIS burger_cam
ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect rviz:=true
ros2 launch autorace_sim autorace_sim.launch.py gui:=false              # headless (tests)
```
Arguments: `camera`, `pitch`, `x`, `y`, `yaw` (start pose, default 0.8 −1.747 0 = start of
the lane), `gui`, `rviz`. The world has the track only (no signs, traffic
light, barriers or tunnel).

## Camera presets (`config/cameras.yaml`)
| Preset | Image | Lens | Use |
|---|---|---|---|
| `burger_cam` | 320×240 | ROBOTIS wide-angle, hfov 182° | same as the official sim |
| `pi_cam_rect` | 400×300 | pinhole, hfov 93°: the lab camera after rectification (Module 5 calibration, scaled ×0.5) | sim images that look like the real ones |

- The robot SDF is built at launch time (`autorace_sim/robot_sdf.py`): the stock burger_cam
  model with its camera sensor replaced, so body, lidar and drive stay identical to ROBOTIS.
- The camera mount (x, y, z, pitch) is in the same file and is also published as TF
  `base_footprint → camera_link → camera_rgb_optical_frame`. The lane pipeline reads it from there.
- Gazebo Harmonic **does not render `<distortion>`**. We checked this: the traffic-light edges
  stay straight. So the real pipeline rectifies its images first, and the sim reproduces the
  rectified camera.

## Topics
`/camera/image_raw`, `/camera/camera_info`, `/scan`, `/odom`, `/tf`, `/cmd_vel`
(`geometry_msgs/TwistStamped` on Jazzy).

## Files
- `worlds/`, `models/`: the ROBOTIS AutoRace 2020 track ported from Gazebo Classic to Harmonic
  (Module 5 script), mission objects removed. The models are © ROBOTIS, Apache-2.0.
- `test/`: presets build a valid SDF, the calibration values are applied, every world model exists,
  and flake8 passes. Run with `colcon test --packages-select autorace_sim`.
