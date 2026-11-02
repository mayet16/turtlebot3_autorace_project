# ROBOTIS AutoRace reference pipeline (guidance)

Source: https://docs.robotis.com/docs/systems/turtlebot3/autonomous_driving/ (read on 24 Oct 2026).
The ROS 2 version targets **Humble** and ROBOTIS says it is **tested only in simulation**. The
real-robot instructions on that page are ROS 1 Noetic only, so for the real robot we use our
own Module 5 setup (camera_ros + compressed stream decoded on the lab PC).

## Setup (Humble, lab PC)
```bash
cd ~/turtlebot3_ws/src/ && git clone https://github.com/ROBOTIS-GIT/turtlebot3_autorace.git
sudo apt install ros-humble-image-transport ros-humble-cv-bridge ros-humble-vision-opencv \
  python3-opencv libopencv-dev ros-humble-image-pipeline
cd ~/turtlebot3_ws && colcon build --symlink-install
# ~/.bashrc
export TURTLEBOT3_MODEL=burger_cam            # the only model AutoRace supports
export GAZEBO_PLUGIN_PATH=$HOME/turtlebot3_ws/build/turtlebot3_gazebo:$GAZEBO_PLUGIN_PATH
```

## Lane-following pipeline (what we reproduce in Part I)
| Step | ROBOTIS command | What it does |
|---|---|---|
| 1 Simulation | `ros2 launch turtlebot3_gazebo turtlebot3_autorace_2020.launch.py` | track + burger_cam |
| 2 Intrinsic calibration | `ros2 launch turtlebot3_autorace_camera intrinsic_camera_calibration.launch.py` | `/camera/image_rect` (not needed in sim: no distortion) |
| 3 Extrinsic calibration | `ros2 launch turtlebot3_autorace_camera extrinsic_camera_calibration.launch.py calibration_mode:=True` | `image_projection` (bird's-eye homography) and `image_compensation` (brightness), tuned in rqt, saved to `projection.yaml` and `compensation.yaml` |
| 4 Lane detection, tuning | `ros2 launch turtlebot3_autorace_detect detect_lane.launch.py calibration_mode:=True` | HSV masks for yellow and white; tune hue, then saturation, then lightness; low lightness is auto-adjusted; save to `param/lane/lane.yaml` |
| 5 Lane detection | `ros2 launch turtlebot3_autorace_detect detect_lane.launch.py` | debug images `/detect/image_lane/compressed`, `/detect/image_yellow_lane_marker/compressed`, `/detect/image_white_lane_marker/compressed` |
| 6 Control | `ros2 launch turtlebot3_autorace_mission control_lane.launch.py` | follows the detected lane centre |

The yellow line must be on the robot's **left** and the white line on its **right**.

## Missions (on hold until the professor answers)
| Mission | ROBOTIS method | ROS 2 example |
|---|---|---|
| Traffic light | red/yellow/green colour masks + circles in an ROI | `detect_traffic_light.launch.py` |
| Signs (intersection, construction, parking, tunnel…) | SIFT matching against reference images | `detect_sign.launch.py mission:=…` |
| Intersection | – | no example code |
| Construction | lidar danger zone → swerve into the other lane and back | `mission_construction.launch.py` |
| Parking | – | no example code |
| Level crossing | red bar mask, line slope → gate open/closed | `detect_level_crossing.launch.py` |
| Tunnel | Nav2 with a map (no lanes) | `mission_tunnel.launch.py` |

## How we use it
- **Lab PC (Humble):** run the official pipeline as the **baseline** (lap time, lane keeping), and
  run ours on the same world for comparison (T09).
- **Laptop (Jazzy):** there is no official Jazzy/Harmonic AutoRace, so we use our ported track
  (`src/autorace_sim`). Our nodes keep the same structure (projection → detection → control) and
  similar topic names, so the two pipelines are easy to compare.
- **Part II:** the page has no deep learning and no dataset. The deep learning detector
  (`src/autorace_lane_ml`) replaces step 4/5 and publishes the same lane-centre output, so the
  controller stays the same.
