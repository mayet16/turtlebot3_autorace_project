# Real robot guide: lane following

How to run our lane following on the lab TurtleBot3 Burger, with the final settings. All results
and how they were found are in `docs/REPORT_NOTES.md`.

Commands marked **[robot]** run on the TurtleBot3 (Raspberry Pi, `ssh`), **[lab PC]** on the lab
computer (Ubuntu 22.04, ROS 2 Humble). None of our code runs on the robot.

## Final settings

| What | Value |
|---|---|
| Camera | `camera_ros` 640x480, **`Saturation` 1.5, `ExposureValue` -1.0** |
| Calibration | `tb3_camera_640x480.yaml` (launch default) = the 800x600 checkerboard calibration ×0.8 (640x480 reads 2560x1920 of the sensor, 800x600 the full 2592x1944: same view within about 1 %) |
| Camera mount | `mount_z` 0.106 m, `mount_pitch` -0.070 rad, `mount_x` 0.076 m (`config/real.yaml`) |
| Lane width | 0.28 m (tape) |
| Classic thresholds | yellow / white contrast 20 / 30, `yellow_s_min` 60 (`config/real.yaml`) |
| Follower (real) | `lookahead` 0.32, `fresh_age` 0.9 s, `memory_time` 1.5 s, `max_clock_skew` 1.5 s (`REAL_FOLLOWER`, `launch/lane_following.launch.py`) |
| Lidar stop | 0.20 m within ±20° ahead, drive on when clear |
| **Part II (U-Net)** | **`detector:=dl v_max:=0.22 a_lat:=0.14`: 3 laps 39.5 / 42.5 / 43.0 s, clean (4 Dec)** |
| Part II classic | `v_max:=0.22 a_lat:=0.12`: 43.3 / 45.5 / 45.8 s (4 Dec); fails at 0.14 and with the lights off |
| Part I demo | classic, `v_max:=0.16 a_lat:=0.06`: 73.7 / 75.3 / 77.1 s (16 Nov, with `offset_span` 1 and `curvature_circle` 0, the defaults then) |

Drive with the yellow line on the left. Battery above 11.5 V. Push the wall panels upright: a
panel leaning into the track (left panel of the start straight, outer panel of the sharp right
bend) triggers the lidar stop.

## 1. Start the robot and the camera [robot]

Terminal A, robot bringup (motors, lidar, odometry):
```bash
ssh ubuntu@<robot_ip>
export TURTLEBOT3_MODEL=burger ROS_DOMAIN_ID=<id>
ros2 launch turtlebot3_bringup robot.launch.py
```
Terminal B, camera:
```bash
ssh ubuntu@<robot_ip>
export ROS_DOMAIN_ID=<id>
ros2 run camera_ros camera_node --ros-args -p format:='RGB888' -p width:=640 -p height:=480 \
    -p Saturation:=1.5 -p ExposureValue:=-1.0
```
Without the two colour parameters the yellow line is faded (default `Saturation` 1.0) or clips to
white by the black panel after the tunnel (default `ExposureValue` 0). Both can be set live:
`ros2 param set /camera Saturation 1.5`, `ros2 param set /camera ExposureValue -1.0`.

## 2. Get the code and build [lab PC]

```bash
git clone https://github.com/<user>/<repo>.git ~/autorace_ws     # next times: git pull
export ROS_DOMAIN_ID=<id> TURTLEBOT3_MODEL=burger
cd ~/autorace_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 topic hz /camera/image_raw/compressed   # ~30 Hz
ros2 topic hz /scan                          # ~5 Hz
```
On a shared PC remove the saved token when you leave: `rm -f ~/.git-credentials`.

**Part II (U-Net) only:**
- The model files go to `~/autorace_ws/models/` (`lane_unet_512x192.onnx` and its `.json`; not in
  git, made by `autorace_dl/export_onnx.py`).
- ONNX Runtime: the lab PC has no pip, so unpack the wheel (Python 3.10) into its own folder:
  `python3 -m zipfile -e onnxruntime-1.22.1-cp310-*.whl ~/onnxruntime_py`.
- In every terminal that starts the detector: `export PYTHONPATH=~/onnxruntime_py:$PYTHONPATH`.
  The node prints `onnxruntime` at start; `opencv` means ONNX Runtime was not found (about 2×
  slower).

## 3. Record a bag

Start it in a terminal that sourced `install/setup.bash` (otherwise `/lane` is not recorded):
```bash
mkdir -p ~/autorace_bags && ros2 bag record -o ~/autorace_bags/$(date +%Y%m%d_%H%M%S)_<name> \
    /camera/image_raw/compressed /camera/camera_info /scan /odom /tf /tf_static /cmd_vel \
    /joint_states /lane /lane/path /control/state /control/target
```

## 4. Detection only (the robot does not move)

```bash
ros2 launch autorace_lane lane_following.launch.py profile:=real drive:=false      # + detector:=dl
```
`rqt_image_view` shows `/lane/debug`: camera image | top view with the found lines | masks.
Push the robot along the track by hand: the text says `both` on straights and `width` is
0.28 m (± 2 cm). The log prints `detection: NN ms/frame` every 100 frames (U-Net on the lab PC:
33-40 ms, classic 6-15 ms).

## 5. Drive

```bash
# Part II final setting
ros2 launch autorace_lane lane_following.launch.py profile:=real detector:=dl v_max:=0.22 a_lat:=0.14
# classic
ros2 launch autorace_lane lane_following.launch.py profile:=real v_max:=0.22 a_lat:=0.12
```
Pause / resume: `ros2 param set /lane_follower enabled false|true`. Ctrl-C stops the robot.
Any parameter can be changed while it drives: `ros2 param set /lane_detector <name> <value>`,
`ros2 param set /lane_follower <name> <value>`.

Before each run: camera at ~30 Hz (Wi-Fi drops slow it to 9-25 Hz and the robot reacts late),
battery above 11.5 V, the wall panels upright.

## 6. Demo video

The final setting, 3 clean laps in a row. Phone video of the robot, a screen recording of
`/lane/debug` and a bag. Note the lap times.

## Troubleshooting

| Problem | What to do |
|---|---|
| `image WxH does not match the camera model` | camera started at another size: restart it at 640x480 (for 800x600 bags pass `calibration_file:=<share>/config/calibration/tb3_camera_800x600.yaml`) |
| lane lost in the bright bends, yellow pale in `/lane/debug` | `ros2 param set /camera Saturation 1.5` |
| parts of the white line yellow in the masks panel | `Saturation` too high for today's light: 1.5, not 2.0 |
| lane lost by the black panel after the tunnel, yellow almost white | `ros2 param set /camera ExposureValue -1.0` |
| node prints `opencv`, not `onnxruntime` | `export PYTHONPATH=~/onnxruntime_py:$PYTHONPATH` in that terminal |
| `autorace_dl` not found | build all packages (no `--packages-select`) |
| robot stops, state `obstacle`, nothing on the track | a wall panel leans in (< 0.20 m within ±20°): push it back; or the lidar stopped (`ros2 topic hz /scan` empty): restart the bringup |
| robot stops, no `/odom`, `turtlebot3_node` gone | battery low: change it, restart the bringup |
| `state: waiting for odom` | robot bringup not running |
| state flips `following` / `memory`, robot slow | camera slow or late (Wi-Fi): `ros2 topic hz /camera/image_raw/compressed` |
| no `/lane` in a recorded bag | the bag terminal did not `source install/setup.bash` |
| clock warning in the follower | harmless (the arrival time is used); sync the clocks if possible |
