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
the lane), `gui`, `rviz`, and the mission arguments below.

## Missions (T08.0)
```bash
ros2 launch autorace_sim autorace_sim.launch.py                                   # all missions
ros2 launch autorace_sim autorace_sim.launch.py missions:=none                    # lanes only
ros2 launch autorace_sim autorace_sim.launch.py missions:=traffic_light,level_crossing
ros2 launch autorace_sim autorace_sim.launch.py arrow:=left parking:=right light_offset:=0.0
ros2 topic echo /mission_world/state          # light, bar, arrow, parked slot, current zone
ros2 topic echo /mission_world/events         # what the robot did (see below)
```
| Argument | Values | Meaning |
|---|---|---|
| `missions` | `all` (default), `none`, or a comma list of `traffic_light`, `intersection`, `construction`, `parking`, `level_crossing`, `tunnel` | a switched-off mission has **no objects** in the world (the real arena does not have all of them) |
| `arrow` | `left`, `right`, `random` (default) | arrow sign at the intersection fork |
| `parking` | `left`, `right`, `random` (default) | slot with the parked TurtleBot3 |
| `light_offset`, `bar_offset` | seconds, `-1` = random (default) | phase of the light / bar cycle, for repeatable tests |

Gazebo Harmonic cannot run the ROBOTIS Classic plugins, so `autorace_sim/missions.py` adapts the
world at launch and the **`mission_world`** node (started when a mission is on) does their job
with the same timing, using the `gz service …/set_pose_vector` call:
- traffic light: red 5 s → yellow 1 s → green 5 s. There are three light models, one per lamp
  texture; only the lit one is above the floor.
- level-crossing bar: down / up every 10 s, at the same poses as the ROBOTIS plugin. The bar
  is static, so the robot cannot push it away.
- intersection: a left or a right arrow sign (the ported `traffic_left` model had a wrong link
  offset of 1.1 m; this is fixed).
- parking: a static TurtleBot3 (burger meshes, collision boxes) in one slot.
- tunnel: the three round obstacles get visuals as tall as their collisions (0.46 m instead of
  0.25 m). The Classic ray sensor of the ROBOTIS simulation hits collisions, but Harmonic's
  gpu_lidar sees only visuals, and its beam (0.172 m) passed over the 0.125 m high visuals.

It is also the **referee**. From `/ground_truth/pose` and the robot footprint (0.147 × 0.178 m)
against the objects' collision shapes (boxes; cylinders as 16-sided prisms),
it publishes on `/mission_world/events` (JSON strings):

| Event | When |
|---|---|
| `zone_enter` / `zone_exit` (+ duration) | the robot enters or leaves the area of a mission |
| `light_passed` (colour, `violation` if red) | the robot front crosses the stop line at the traffic light |
| `contact` (object) | the footprint touches a sign, the light, the bar, a barrier, a tunnel wall or obstacle, or the parked robot |
| `stopped` (slot, `fully_inside`, `free_slot`) | the robot stood still for 2 s in the parking area (moved < 2 cm, turned < 0.05 rad: the simulated burger creeps ~0.5 cm/s after a stop; turning on the spot is not a stop) |

`lane_monitor` (autorace_lane) records these events in its run summary, together with the closest
distance to each object, and marks contacts and violations on the path plot. This works in sim
only. On the lab PC (Humble), the official Classic world has the original plugins.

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
- `worlds/`, `models/`: track ported from Gazebo Classic by `scripts/port_autorace_world.py`
  (Module 5). The models are © ROBOTIS, Apache-2.0.
- `test/`: presets build a valid SDF, the calibration values are applied, every world model exists,
  each mission can be switched on/off alone, the light/bar cycles, contact and parking geometry,
  and flake8 passes. Run with `colcon test --packages-select autorace_sim`.
