# TurtleBot3 AutoRace: camera-based lane following

Final project of the Robotics Project course (M2 VIBOT, 2026). A TurtleBot3 Burger follows the
lane of the AutoRace track using only its camera (lidar only as a safety stop), in simulation
and on the real robot.
Team: Mayet Bekele Sharew, Mohamod Haroon han.

- **Part I:** classic lane detection (no learning) and a pure-pursuit controller.
- **Part II:** a deep-learning lane detector trained on the class-labelled AutoRace dataset
  (planned; it will publish the same `Lane` message, so the controller stays unchanged).

## Pipeline
```
camera ──► bird's-eye view ──► lane detector ──► /lane ──► lane follower ──► /cmd_vel
           (calibrated IPM)    (colour + contrast   (centre path,   (pure pursuit,
                                masks, line fit)     confidence)     curve speed limit,
                                                                     path memory, lidar stop)
```
- **Bird's-eye view:** inverse perspective mapping from the camera model (intrinsic
  calibration + mount pose), with the lens distortion undone in the same remap.
- **Lane detector:** adaptive colour masks (local contrast plus hue/saturation) for the yellow
  (left) and white (right) lines, line tracing and orientation, centre path from both lines or
  from one line shifted by half a lane.
- **Lane follower:** pure pursuit on the centre path, stored in the odometry frame so that the
  camera delay is compensated. Look-ahead `Ld = (L0 + k·v) / (1 + c·κ)`, speed
  `v = min(v_max, √(a_lat/κ), ω_max/|κ|)`, so the robot slows down before a bend. Short lane
  losses are bridged with the remembered path; it stops for anything closer than 0.20 m ahead.

## Layout
```
src/
  autorace_interfaces/  Lane message (shared by the Part I and Part II detectors)
  autorace_lane/        camera models, bird's-eye view, lane detector, controller, launch files
  autorace_sim/         AutoRace 2020 track for Gazebo Harmonic (ROS 2 Jazzy), camera presets
  autorace_dl/          Part II: U-Net lane masks (training, ONNX, lane_detector_dl node), evaluation vs Part I
docs/                   report notes, real-robot guide and lab notes, figures, result summaries
media/                  videos
datasets/               Part II training data (not in git)
```

## Build
The real path contains spaces, which break ROS `setup.bash`, so build from the symlink
`~/autorace_ws`.
```bash
cd ~/autorace_ws
source /opt/ros/jazzy/setup.bash          # humble on the lab PC
colcon build --symlink-install && source install/setup.bash
```

## Run
Simulation (laptop, Jazzy + Gazebo Harmonic):
```bash
ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect
ros2 launch autorace_lane lane_following.launch.py                  # v_max 0.12 m/s
ros2 launch autorace_lane lane_following.launch.py v_max:=0.22 a_lat:=0.20   # fast mode
```
Real robot (lab PC, Humble; robot bringup and camera at **640x480, `Saturation` 1.5,
`ExposureValue` -1.0** on the robot, see the guide step 1):
```bash
ros2 launch autorace_lane lane_following.launch.py profile:=real drive:=false   # detection only
ros2 launch autorace_lane lane_following.launch.py profile:=real v_max:=0.12    # demo setting
ros2 launch autorace_lane lane_following.launch.py profile:=real v_max:=0.14 a_lat:=0.05   # fastest
ros2 launch autorace_lane lane_following.launch.py profile:=real detector:=dl   # Part II U-Net masks
```
`detector:=dl` needs the exported model in `~/autorace_ws/models/` (`model:=` to choose another
one); see [src/autorace_dl/README.md](src/autorace_dl/README.md).
Full procedure (start-up, mount check, tuning, speed steps):
[docs/lab_notes/REAL_ROBOT_GUIDE.md](docs/lab_notes/REAL_ROBOT_GUIDE.md).

## Results
| Setting | Result |
|---|---|
| Detection, sim (100 random poses) | lane found 91 %, centre path error median 2.6 cm / 7.3° |
| Lane following, sim (11.8 m section) | 0 line crossings from 0.12 m/s (164 s) up to 0.22 m/s with a_lat 0.20 (97 s) |
| Lighting robustness, sim | adaptive masks 91–93 % under gain 0.3–0.5, gamma, blur, shadow (fixed HSV: fails at gain 0.3) |
| Real robot, camera calibration | lane width 0.28 m measured 28.6–28.8 cm in the bird's-eye view |
| Real robot, camera | 640x480 (image delay 0.07 s instead of 0.5-1.0 s at 800x600), 800x600 calibration ×0.8; camera Saturation 1.5 and ExposureValue -1.0 for stable line colours |
| Real robot, 0.12 m/s (10 Nov) | 3 laps 99.8 / 103.5 / 101.9 s, no stop |
| Real robot, faster | v_max 0.14 / a_lat 0.05: 2 laps 82.1 / 84.1 s; v_max 0.16 / a_lat 0.06: 1 lap 75.0 s; no lane loss in both, limited by a wall panel leaning into a sharp bend (lidar safety stop) |
| Real robot, final demo, 0.16 / 0.06 | 3 laps 73.7 / 75.3 / 77.1 s, no stop, lane never lost, image delay 0.06 s (wall panel held in place) |

Details, numbers and figure paths: [docs/REPORT_NOTES.md](docs/REPORT_NOTES.md).

## Acknowledgements
ROBOTIS TurtleBot3 and turtlebot3_autorace (track models, Apache-2.0); the course's Module 5
camera calibration and real-robot setup.
