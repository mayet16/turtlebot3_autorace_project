# TurtleBot3 AutoRace: camera-based lane following

Final project of the Robotics Project course (M2 VIBOT, 2026). A TurtleBot3 Burger follows the
lane of the AutoRace track using only its camera (lidar only as a safety stop, so the robot does not collide and get damaged), in simulation
and on the real robot.
Team: Mayet Bekele Sharew, M. Haroon Khan.

- **Part I:** classic lane detection (no learning) and a pure-pursuit controller.
- **Part II:** a U-Net (ResNet-18 encoder) trained on the class-labelled AutoRace dataset gives
  the line masks instead of the colour masks (`detector:=dl`); the rest of the pipeline and the
  controller stay the same.

## Pipeline
![Pipeline: camera on the robot, over Wi-Fi to the lab PC (bird's-eye view, lane detector, lane follower), commands back to the motors](docs/images/pipeline.png)

```
camera ──► bird's-eye view ──► lane detector ──► /lane ──► lane follower ──► /cmd_vel
           (calibrated IPM)    (colour masks or     (centre path,   (pure pursuit,
                                U-Net, line fit)     confidence)     curve speed limit,
                                                                     path memory, lidar stop)
```
- **Bird's-eye view:** inverse perspective mapping from the camera model (intrinsic
  calibration + mount pose), with the lens distortion undone in the same remap.
- **Lane detector:** line masks for the yellow (left) and white (right) lines, from adaptive
  colour masks (local contrast plus hue/saturation, Part I) or from the U-Net (Part II), then
  line tracing and orientation, centre path from both lines or from one line shifted by half a
  lane.
- **Lane follower:** pure pursuit on the centre path, stored in the odometry frame so that the
  camera delay is compensated. Look-ahead `Ld = (L0 + k·v) / (1 + c·κ)`, speed
  `v = min(v_max, √(a_lat/κ), ω_max/|κ|)`, so the robot slows down before a bend. Short lane
  losses are bridged with the remembered path; it stops for anything closer than 0.20 m ahead.

![Part I debug view on the robot: camera image, top view with both lines and the centre path, classic colour masks](docs/images/part1_detection_classic.jpg)
*Part I on the robot: camera image (red: floor area used), top view with the yellow line (magenta),
the white line (blue) and the centre path (green), and the classic colour masks.*

## Layout
```
src/
  autorace_interfaces/  Lane message (shared by the Part I and Part II detectors)
  autorace_lane/        camera models, bird's-eye view, lane detector, controller, launch files
  autorace_sim/         AutoRace 2020 track for Gazebo Harmonic (ROS 2 Jazzy), camera presets
  autorace_dl/          Part II: U-Net lane masks (training, ONNX, lane_detector_dl node), evaluation vs Part I
docs/                   report (PDF), README images, report notes, real-robot guide and lab notes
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
ros2 launch autorace_lane lane_following.launch.py profile:=real detector:=dl v_max:=0.22 a_lat:=0.12  # Part II final
ros2 launch autorace_lane lane_following.launch.py profile:=real v_max:=0.22 a_lat:=0.12  # classic detector
```
`detector:=dl` needs the exported model in `~/autorace_ws/models/` (`model:=` to choose another
one); see [src/autorace_dl/README.md](src/autorace_dl/README.md) and the next section.
Start-up, build, final settings and troubleshooting:
[docs/lab_notes/REAL_ROBOT_GUIDE.md](docs/lab_notes/REAL_ROBOT_GUIDE.md).

## U-Net model for Part II (not in the repository)
The trained network is not included (`*.onnx` files are not in git). `detector:=dl` loads
`~/autorace_ws/models/lane_unet_512x192.onnx` (plus the `.json` with its input size, written next to
it by the export). To create it:
1. **Dataset:** the class-labelled AutoRace dataset (polygons `white_line` / `yellow_line`, see
   [docs/DATASET.md](docs/DATASET.md)), converted to image / mask pairs and cropped to the bottom half:
   ```bash
   ros2 run autorace_dl prepare_dataset <dataset folder> --crop 0.5   # -> datasets/autorace_seg_crop
   ```
2. **Training** needs PyTorch and torchvision (not part of ROS), e.g. in a virtual environment
   (`pip install torch torchvision opencv-python numpy pillow matplotlib onnx`). Our final model: ResNet-18 encoder,
   512x192 input, 40 epochs (about 25 min on a 16-thread CPU):
   ```bash
   PYTHONPATH=src/autorace_dl python3 -m autorace_dl.train --epochs 40 --width 512 --height 192
   ```
3. **Export to ONNX** for the ROS node (PyTorch environment, ROS sourced):
   ```bash
   PYTHONPATH=src/autorace_dl:$PYTHONPATH python3 -m autorace_dl.export_onnx \
       results/part2_train/<run>/best.pt --out models/lane_unet_512x192.onnx
   ```
4. **Run time:** the node needs no PyTorch. It uses ONNX Runtime if installed, else OpenCV `cv2.dnn`
   (about 2x slower). Install ONNX Runtime into its own folder so that ROS's numpy is not changed:
   ```bash
   pip3 install --no-deps --target ~/onnxruntime_py onnxruntime   # Humble / Python 3.10: 1.22.1
   export PYTHONPATH=~/onnxruntime_py:$PYTHONPATH
   ros2 launch autorace_lane lane_following.launch.py profile:=real detector:=dl drive:=false  # check
   ```

## Results
All laps at the robot's top speed, 0.22 m/s; a setting is written `v_max / a_lat`.
| Setting | Result |
|---|---|
| Detection, sim (100 random poses) | lane found 91 %, centre path error median 1.9 cm / 6.3° |
| Lane following, sim (11.8 m section) | 0 line crossings from 0.12 m/s (160 s) up to 0.22 m/s with a_lat 0.20 (98-104 s) |
| Lighting robustness, sim | adaptive masks 91–93 % under gain 0.3–0.5, gamma, blur, shadow (fixed HSV: fails at gain 0.3) |
| Real robot, camera calibration | lane width 0.28 m measured 28.6–28.8 cm in the bird's-eye view |
| Real robot, camera | 640x480 (image delay 0.07 s instead of 0.5-1.0 s at 800x600), 800x600 calibration ×0.8; camera Saturation 1.5 and ExposureValue -1.0 for stable line colours |
| Part I, real robot, classic 0.22 / 0.12 | 3 laps 46.7 / 45.6 / 46.1 s, no stop (robot top speed); fails at 0.22 / 0.14 and with the ceiling lights off |
| Part II, U-Net test images | mean IoU 0.783 (classic 0.645); ResNet-34 encoder 0.768 and 1.4× slower, so ResNet-18 |
| Part II, real robot, U-Net 0.22 / 0.12 | 3 laps 45.4 / 45.8 / 46.2 s, no stop, lane never lost; lights off: 2 laps 46.8 / 46.0 s |
| Part II, real robot, U-Net 0.22 / 0.14 | 3 laps 39.5 / 42.5 / 43.0 s, but not stable: 3-4 laps, sometimes loses the lane in a bend, often in lap 3; classic fails at 0.14 |
| Real robot, latency camera → motor command (median) | U-Net 168 ms (camera + Wi-Fi 77, PC 56, follower 26); classic 137 ms (87, 16, 26) |


### Part I: classic detector and lane follower
| Simulation, 0.22 / 0.20: 0 line crossings | Real robot, 0.22 / 0.12: 46.7 / 45.6 / 46.1 s |
|---|---|
| ![Simulated path on the 11.8 m section, coloured by the distance from the lane centre](docs/images/part1_sim_path.png) | ![Part I demo on the robot with the debug view](docs/images/part1_robot_demo.jpg) |

### Part II: U-Net
![U-Net with a ResNet-18 encoder: encoder, bottleneck, decoder with skip connections](docs/images/unet_architecture.png)

![Training: loss and validation mean IoU over 40 epochs; epoch 22 kept](docs/images/training.png)

**Test images, U-Net vs classic:** mean IoU 0.645 → 0.783 in the bird's-eye view region.

![Test mean IoU, classic vs U-Net, per lighting and region](docs/images/iou_test.png)

![Test images: camera crop, label, classic masks, U-Net masks](docs/images/examples.jpg)

**Lights off, same frames:** the classic detector finds no lane in 28.3 % of the frames, the U-Net in 0 %.

![Lights off at the same place: classic (top) finds no lane, U-Net (bottom) finds both lines](docs/images/lights_off_classic_vs_unet.png)

**U-Net on the robot,** lights on and ceiling lights off:

![U-Net demo frames, lights on and lights off: arena and debug view](docs/images/unet_robot_lights_on_off.jpg)

### Lap times and latency
![Lap times of the final pipeline: classic vs U-Net, lights on and off, 0.12 and 0.14](docs/images/lap_times.png)

![Latency from the image on the robot to the motor command: U-Net 168 ms, classic 137 ms](docs/images/latency.png)

Demo videos (Google Drive): [Part I, simulation](https://drive.google.com/file/d/1MY2vFH086XrAgTuT6aERW5pnFhE5uTsE/view?usp=sharing) · [Part I, real robot](https://drive.google.com/file/d/1prX30WPB1BeEi3vBvBKSLwvsXxaqN3Kb/view?usp=sharing) · [Part II, U-Net](https://drive.google.com/file/d/1ZVZEI-mvdM-J_5zGfZmue8465nxkN0K-/view?usp=sharing) · [Part II, U-Net, lights off](https://drive.google.com/file/d/1oCef5hCyQRaLavjYZDrtNcuEpXzRZ39K/view?usp=sharing)

Report (PDF): [docs/report/report.pdf](docs/report/report.pdf). Details and numbers:
[docs/REPORT_NOTES.md](docs/REPORT_NOTES.md).

## Acknowledgements
ROBOTIS TurtleBot3 and turtlebot3_autorace (track models, Apache-2.0); the course's Module 5
camera calibration and real-robot setup.
