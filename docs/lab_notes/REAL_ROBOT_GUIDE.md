# Real robot lab guide: lane following (T10/T11)

Goal of the lab days: lane following on the real TurtleBot3 Burger in the arena, then the demo
video for the presentation.

Commands marked **[robot]** run on the TurtleBot3 (Raspberry Pi, `ssh`), **[lab PC]** on the lab
computer (Ubuntu 22.04, ROS 2 Humble). Robot start-up and camera commands are the same as in
Module 5 (`Module 5 perception-exercise-solution/perception_ws/LAB_REAL_ROBOT.md`).

## What we already know

| What | Value | Source |
|---|---|---|
| Camera | `camera_ros`, **640x480, `Saturation` 1.5, `ExposureValue` -1.0** (since 10 Nov; 9 Nov: Saturation 2.0; before 800x600), wide lens (~93°), strong barrel distortion | Module 5 lab, 9-10 Nov |
| Calibration | 800x600: fx = fy = 380.6 px, k1 = -0.33, RMS 0.184 px (`tb3_camera_800x600.yaml`); **640x480 = the same ×0.8** (`tb3_camera_640x480.yaml`, launch default): 640x480 reads 2560x1920 of the sensor (`ScalerCrop`), 800x600 the full 2592x1944, so ×0.8 is accurate to about 1 % | Module 5 lab, 9 Nov |
| Lane width (arena) | **0.28 m** (sim 0.22) | tape, 2 Nov |
| Camera tilt and height | **pitch -0.070 rad, mount_z 0.106 m** (ruler said 0.13 m; 0.106 makes the lane come out 0.28 m); same at 640x480. mount_check on 9 Nov gave -0.024 / 0.122 (800x600) and -0.018 / 0.125 (640x480), but -0.024 / 0.122 drove worse (stuck twice at the outer wall in a right bend) | mount_check + live sweep, 2 Nov; 9 Nov |
| Our sim camera | horizontal, 0.093 m high: very close to the real one | `autorace_sim/config/cameras.yaml` |
| Real line colours | yellow H 23-31, S 95-238, V 43-179; white S 7-39; floor V ≈ 27 (lights off) | our 22 labelled images |
| Real line contrast | **weaker than in the sim**: with the sim thresholds (contrast 40/50) the masks keep only 20-30 % of the real line pixels; contrast 20 doubles yellow at 94 % precision | 22 labelled images, 28 Oct (approximate: mount of that folder unknown) |
| Thresholds in use | yellow/white contrast 20/30, yellow_s_min 60 (2 Nov: 100; the yellow in the bright bend after the tunnel has S ≈ 72), white_s_max 60 (lane.yaml) | 2 Nov, 9 Nov |
| Camera delay | 800x600: **images arrive 0.45-1.0 s after their stamp** (run B: median 0.54 s; odom/scan 0.07 s); **640x480: 0.07 s**. The follower trusts the stamps for `profile:=real` (`fresh_age 0.9`, `memory_time 1.5`, `max_clock_skew 1.5`) | 2 Nov, 9 Nov |
| Colours at 640x480 | at the default `Saturation` 1.0 the yellow is faded (S median 61, 800x600: 120) and the lane is lost 23 % of the time; `Saturation` 2.0: yellow S 145 (9 Nov), but on 10 Nov the brightest parts of the white line got a warm tint (S up to ~100, hue 16-18) and landed in the yellow mask → robot went to the white side in the S-bend. **`Saturation` 1.5**: white S median 24 (0 px in the yellow mask), yellow S ~180 | 9-10 Nov |
| Exposure by the black panel | after the tunnel the big black panel fills the view, auto exposure brightens and the yellow clips (V 250-255, S ~50) → lane lost (2.8 s and 6.7 s on 10 Nov). **`ExposureValue` -1.0**: clipped yellow 47 % → 2 %, S 103 → 132 at that spot; start straight both lines 100 %, white S 4-20 | 10 Nov |
| Final runs | **3 laps (demo)**: v_max 0.12 / a_lat 0.04, Saturation 1.5: **99.8 / 103.5 / 101.9 s**, no stop, lane lost 0.8 s (left hairpin, bridged). **Fastest**: v_max 0.14 / a_lat 0.05, + ExposureValue -1.0: **82.1 / 84.1 s** (-18 %), no lane loss; only limit the leaning wall panel (0.6 s stop, stuck in lap 3). **Fastest lap**: v_max 0.16 / a_lat 0.06: **75.0 s**, no lane loss; lap 2 stopped by the leaning panel. Lane following is not the limit at these speeds, the lidar stop at that panel is. **Final demo (16 Nov)**: v_max 0.16 / a_lat 0.06, panel held in place: 3 laps **73.7 / 75.3 / 77.1 s**, no stop, no lane loss, lidar min 0.22 m | 10 Nov (bags `20261110_155135_final_3laps_640`, `20261110_170831_speed_014_alat005_ev1`, `20261110_173947_speed_016_alat006_ev1`); 16 Nov (`20261116_122133_demo_016_alat006`) |
| Crop in the camera (not kept) | 720x260, `ScalerCrop` [130, 1102, 2332, 842], `sensor_mode` 1296:972: geometry correct and 59 % less Wi-Fi data; 3 laps **79.9 / 78.0 / 89.4 s**, but slower than 640x480 (camera 20 Hz, 3.0 s wall-panel stop, about 14 s crawl at a kinked line section in lap 3). **Keep 640x480** | 23 Nov (bag `20261123_100151_crop_016_alat006`) |
| Speed on this track | **v_max hardly matters**: v = min(v_max, sqrt(a_lat/κ_path), ω_max/\|κ\|) × (0.5 + 0.5·confidence); the track curves almost everywhere and usually one line is seen (confidence 0.6 → ×0.8). v_max 0.12 → 0.14 at a_lat 0.04: same mean speed (0.061 m/s), lap 99.3 s. **a_lat sets the lap time**: 0.05 → +8 % mean speed, +15 % in bends; 0.06 → the robot comes out of the sharp right bend too wide (wall stop). | 10 Nov |
| Part II final setting (4 Dec) | **U-Net 0.22 / 0.14 + bend fixes: 3 laps 39.5 / 42.5 / 43.0 s, clean.** Start with `detector:=dl v_max:=0.22 a_lat:=0.14`, then `ros2 param set /lane_detector offset_span 2` and `ros2 param set /lane_follower curvature_circle 0.08` (until they are the defaults in the code). Same fixes at 0.22 / 0.12: U-Net 43.0 / 45.7 / 44.6 s, classic 43.3 / 45.5 / 45.8 s (both clean); classic fails at 0.14. `lookahead_gain 0.3` and a_lat 1.0 fail. Before each run: camera ~30 Hz (Wi-Fi drops slow the camera to 9-25 Hz and make the robot react late), battery > 11.5 V, the left panel on the start straight upright (leaning in = lidar stop) | 4 Dec (bags `20261204_171748_step3_3laps_dl_022_alat014_span2_circle008`, `20261204_172408_classic_3laps_022_alat012_span2_circle008`) |
| Part II U-Net on the robot | `detector:=dl` (run 2 U-Net 512x192, ONNX Runtime in `~/onnxruntime_py`, every terminal: `export PYTHONPATH=~/onnxruntime_py:$PYTHONPATH`): 35-38 ms/frame on the lab PC (8 threads best), /lane ~24 Hz. **Best: v_max 0.22 / a_lat 0.12: 3 laps 50.7 / 53.0 / 55.6 s, no stop, lane never lost** (0.22 / 0.10: 58.1 / 62.3 / 60.7 s; 0.16 / 0.06: 77.3 / 81.9 / 78.9 s). a_lat 0.14 fails (wall stops in the tunnel / black-panel bends). Rerun 0.22 / 0.12: 52.5 / 55.0 / 55.1 s; 0.17 / 0.12: same lap time, more room at the walls. a_lat 0.18 / 1.0, no lidar stop, smaller stop zone (0.15-0.17 m) and the opposite direction fail or are not faster: **keep 0.20 m / ±20° and drive with yellow on the left.** **Classic fails at 0.22 / 0.12** (first bend: takes the yellow line of another part of the track, goes to the white side) and at 0.22 / 0.10. **Lights off:** U-Net 0.22 / 0.12: 3 laps 49.9 / 58.0 / 53.3 s, lane never lost; classic fails even at 0.16 / 0.06 (no lane 83 % on the straight). The lab PC has no pip: unpack the wheel with `python3 -m zipfile -e <whl> ~/onnxruntime_py`; build all packages (no `--packages-select`) so that `autorace_dl` is built | 30 Nov (bags `20261130_100319_dl_3laps_022_alat012_claude`, `20261130_102011_classic_1lap_022_alat012_claude`, lights off `20261130_105635_dl_3laps_022_alat012_lightsoff`, `20261130_105950_classic_3laps_016_alat006_lightsoff`, rerun `20261130_143612_dl_3laps_022_alat012_rerun`) |
| Speed at our best settings | Bend speed limit v = sqrt(a_lat × r), sharpest bends r ≈ 0.23 m. **U-Net, 0.22 / 0.12:** limit **0.17 m/s**; measured (odometry, median) **0.09 m/s in the sharp bends, 0.13 m/s in the wide bends, 0.15 m/s on the straights, mean 0.12 m/s** (20.1 m in 169 s). **Classic, 0.16 / 0.06 (Part I demo):** limit **0.12 m/s**; measured **0.07 / 0.10 / 0.10 m/s, mean 0.085 m/s** (19.7 m in 233 s) | 30 Nov (bags `20261130_100319_dl_3laps_022_alat012_claude`, `20261116_122133_demo_016_alat006`) |
| Yellow touch before the tunnel | at 800x600 the faded yellow at the end of the long right bend was taken as the white line ("white only", centre 14 cm too far left), the robot steered left onto the yellow; `white_s_max` 40 fixes it offline, not needed with Saturation 2.0 (professor: touching is fine if the robot does not fail) | 9 Nov |
| Outer wall in the sharp right bend | the panel leans into the track: lidar stop at 0.17-0.20 m / +20°; at a_lat ≥ 0.05 the robot passes at the 0.20 m stop limit (stopped in 4 of 5 faster runs); push the panel back | 9-10 Nov |
| Robot side | camera stalled 3× and the lidar once on 9 Nov afternoon (node alive, no data); low battery made it worse (camera 14 → 0 Hz). On 10 Nov a low battery stopped `turtlebot3_node` (no /odom, no /battery_state) while camera and lidar kept running. Check rates and the battery before every run | 9-10 Nov |
| Risk | window reflections on the glossy floor are bright and grey like white lines | dataset images |

### Camera settings compared (9 Nov, 2 laps each, v_max 0.12, same track, mount and lights)

| Camera | Laps | Lane lost / stops | No lane | Yellow S (median) | Faded-yellow frames | Closest to yellow | Image delay |
|---|---|---|---|---|---|---|---|
| 800x600 (run B) | 86.7 / 92.8 s | 0 / 0 | 0 % | 120 | 14 % | 10.6 cm | 0.54 s (0.31-0.63) |
| 640x480, Saturation 1.0 | 146 s (1 lap) | 7 (one 9 s) | 23 % | 61 | 46 % | – (lane lost too often) | 0.09 s |
| **640x480, Saturation 2.0** | **98.0 / 95.0 s** | **0 / 0** | 1.9 % | **145** | **4 %** | 10.5 cm | **0.07 s** (0.06-0.07) |

All values from the bags: image delay = arrival on the lab PC minus the image stamp; yellow S =
median saturation of the bright yellow-hue line pixels per frame; faded = frames with median
S < 60 (= `yellow_s_min`); closest to yellow = robot centre to the detected yellow line in the
odometry frame (half the robot is 8.9 cm). The 640x480 Saturation 1.0 run had `white_s_max` 40
set live. Bags: `20261109_114019_lensfix_2laps_012`, `20261109_173023_cam640_wsmax40_2laps_012`,
`20261109_174534_cam640_sat2_2laps_012`.

**Why 640x480 (and why without a new calibration).** At 800x600 the images reach the lab PC
0.5-1.0 s late, so the robot steers on an old view (the follower has to accept images up to
0.9 s old). The professor suggested a lower resolution: at 640x480 the delay is 0.07 s. A new
checkerboard calibration was not needed because 640x480 is almost the same picture, only smaller:
640x480 reads 2560x1920 of the sensor (camera_ros `ScalerCrop` [16, 0, 2560, 1920]) and 800x600
the full 2592x1944 (23 Nov), about 1 % more. So the focal length and the image centre shrink by
640/800 = 0.8 and the lens distortion (in normalised coordinates) stays the same, accurate to
about 1 %. Check: mount_check on the same straight gives pitch -0.018 / z 0.125 at 640x480 with
the scaled calibration and -0.024 / 0.122 at 800x600 (0.3° / 3 mm apart). This is
the difference to 400x300 (2 Nov), which is another sensor area (+0.019 / 0.129) and needed its
own geometry.

**Why `Saturation` 2.0.** The 640x480 mode gives paler colours than 800x600 (another sensor mode
of the camera pipeline): the yellow line's saturation fell from 120 to 61, half of the yellow
pixels dropped below `yellow_s_min` 60, faded yellow ended up in the white mask, and the robot
lost the lane in the bright bends (23 % no lane, one lap in 146 s). Instead of lowering the
detector thresholds towards the white line (white S up to ~25; offline 25/35 still left 15 % no
lane), the colour was raised in the camera itself: the libcamera control `Saturation` 1.0 → 2.0
gives yellow S 145 (more than at 800x600) while white stays at S 4-22, so the cloned detector
thresholds work unchanged.

**10 Nov update: `Saturation` 1.5 and `ExposureValue` -1.0.** With other light on 10 Nov, 2.0 also
coloured the brightest parts of the white line (S up to ~100, hue 16-18), some of it landed in
the yellow mask and the robot went to the white side in the S-bend; 1.5 removes that (white S
median 62 → 24) and keeps the yellow strong (S ~180). The second problem was exposure: by the big
black panel after the tunnel the camera's auto exposure brightens the image and the yellow line
clips to white (V 250-255); `ExposureValue` -1.0 keeps it coloured (clipped 47 % → 2 %).

## 0. Plan: everything runs on the lab PC

The laptop cannot join the robot's router network, so: push the code to our GitHub repository
from the laptop (Mayet does the git steps), clone / pull it on the lab PC, build and run it
there (ROS 2 Humble). Results (bags, check images, lab notes) come back the same way or on a
USB stick. Bring a tape measure, a ruler and a phone (video).

## 1. Start the robot and the camera

**[robot]** terminal A: robot bringup (motors, lidar, odometry):
```bash
ssh ubuntu@<robot_ip>
export TURTLEBOT3_MODEL=burger ROS_DOMAIN_ID=<id>
ros2 launch turtlebot3_bringup robot.launch.py
```
**[robot]** terminal B: camera (course command):
```bash
ssh ubuntu@<robot_ip>
export ROS_DOMAIN_ID=<id>
ros2 run camera_ros camera_node --ros-args -p format:='RGB888' -p width:=640 -p height:=480 \
    -p Saturation:=1.5 -p ExposureValue:=-1.0
```
**640x480 with `Saturation` 1.5 and `ExposureValue` -1.0** (10 Nov; see "What we already know"
for why not 2.0 / 0). 640x480 since 9 Nov, professor's advice for the delay: the images
arrive 0.07 s after their stamp instead of 0.45-1.0 s at 800x600. 640x480 shows almost the same
view as 800x600 (about 1 % less sensor area), so the launch file's default calibration
`tb3_camera_640x480.yaml` (the 800x600 one ×0.8) and the 2 Nov mount values fit.
**Do not forget the two colour parameters**: at the default `Saturation` 1.0 this mode gives a
faded yellow (S ≈ 61) and the robot loses the lane in the bright bends; at the default `ExposureValue` 0 the yellow clips to white by the black panel after
the tunnel. Both can be set live: `ros2 param set /camera Saturation 1.5`,
`ros2 param set /camera ExposureValue -1.0`. The detector refuses any other image size
(`image WxH does not match the camera model`); for 800x600 (old bags) add
`calibration_file:=$(ros2 pkg prefix autorace_lane)/share/autorace_lane/config/calibration/tb3_camera_800x600.yaml`.
400x300 (2 Nov) is another sensor area (mount_check +0.019 / 0.129) and was not used.

## 2. Get the code, build, check the connection [lab PC]

First time (clone into `~/autorace_ws`, all commands below use this path):
```bash
git clone https://github.com/<user>/<repo>.git ~/autorace_ws
```
Next times: `cd ~/autorace_ws && git pull`. On a shared PC remove the saved token when you
leave: `rm -f ~/.git-credentials`.

Every new terminal:
```bash
export ROS_DOMAIN_ID=<id> TURTLEBOT3_MODEL=burger
cd ~/autorace_ws && source /opt/ros/humble/setup.bash
```
Build (first time and after each pull), then check that the robot topics arrive:
```bash
colcon build --symlink-install --packages-select autorace_interfaces autorace_sim autorace_lane
source install/setup.bash
ros2 topic hz /camera/image_raw/compressed   # 10-30 Hz
ros2 topic hz /scan                          # ~5 Hz
```
Our nodes read the compressed stream directly (no republish needed).

**Clocks.** The image stamps come from the Pi's clock. If the Pi and the lab PC clocks differ,
the lane follower prints `image stamps are +X s off this clock ... using the arrival time` and
keeps working (it then uses the arrival time). Better to sync them anyway: ask for
`sudo chronyc makestep` or check with `date` on both.

## 3. Record a bag first (data for later, even if the rest fails)

Drive one or two laps by hand while recording:
```bash
# terminal 1 (Ctrl-C to stop); the same command records every run, with another name
mkdir -p ~/autorace_bags && ros2 bag record -o ~/autorace_bags/$(date +%Y%m%d_%H%M%S)_teleop_lap \
    /camera/image_raw/compressed /camera/camera_info /scan /odom /tf /tf_static /cmd_vel \
    /joint_states /lane /lane/path /control/state /control/target
ros2 run turtlebot3_teleop teleop_keyboard   # terminal 2
```
Saved in `~/autorace_bags/<date>_teleop_lap/`. If the lights can be switched, record both.
At home: `ros2 bag play <folder> --loop` + detection (step 5) = tuning without the robot.

## 4. Measure the camera mount (10 minutes)

1. With the tape measure: **lane width** = centre of the yellow line to centre of the white line
   on a straight part, and **mount_x** = wheel axle to the camera lens (horizontal, m). Height
   of the lens above the floor (mount_z) with the ruler, as a check.
2. Put the robot on a **long straight** part, in the middle of the lane, pointing along it.
3. Run:
   ```bash
   python3 mount_check.py --grab /camera/image_raw/compressed \
       --lane-width <measured> --mount-x <measured> --mount-z <measured> --out ~/mount
   ```
   It prints `mount_pitch` and `mount_z` and writes two check images:
   - `~/mount_lines.png`: the line pixels used (yellow / magenta) and the fitted lines (red).
     The magenta must be the white line, not a reflection; if not, move the robot or use `--roi`.
   - `~/mount_top.png`: bird's-eye view with these values. **On a straight lane both lines must
     be straight, parallel, and on the green guides.**
4. Repeat at 2-3 places; the pitch should agree within ~1°. Write the values in
   `src/autorace_lane/config/real.yaml` (`mount_x`, `mount_z`, `mount_pitch`), and the lane width
   in the `lane_detector:` part of `real.yaml` (`lane_width`) and in `REAL_FOLLOWER` in
   `launch/lane_following.launch.py`. Do not change `config/lane.yaml` / `control.yaml`: they
   are the sim values; `real.yaml` and `REAL_FOLLOWER` are loaded after them and win.

Tested in the sim (true pitch 0 / 0.20 / 0.35 rad): error ≤ 0.02 rad on a straight, height
± 1 mm; a bend within 0.5 m ahead adds ~1°.

## 5. Detection only (the robot does not move)

```bash
ros2 launch autorace_lane lane_following.launch.py profile:=real drive:=false
```
`rqt_image_view` opens on `/lane/debug`: camera image | top view with the found lines | masks.
Check while pushing the robot by hand along the track:
- the top line of text says `both`, and `width` is the measured lane width (± 2 cm);
- in the masks panel the lines are **continuous**. If they are broken into pieces (expected:
  the real lines have less contrast than in the sim), lower the contrast thresholds live:
  ```bash
  ros2 param set /lane_detector yellow_contrast 20
  ros2 param set /lane_detector white_contrast 30
  ```
  Then check that no reflection / wall edge appears as a white line. Other parameters:
  `yellow_s_min` (yellow too dim: 60), `white_s_max` (white looks coloured: 80, or
  `white_balance true` for a colour cast), `max_line_width` (white lines wider than 4.5 cm).
- Values that work: write them in the `lane_detector:` part of `config/real.yaml` (not in
  `lane.yaml`, which is the sim's).

## 6. Drive

Slowly first, one hand ready to lift the robot:
```bash
ros2 launch autorace_lane lane_following.launch.py profile:=real v_max:=0.06
```
Pause / resume: `ros2 param set /lane_follower enabled false|true`. Ctrl-C stops the robot.
The robot stops by itself if something is < 0.20 m in front (lidar) or the lane is lost.

**Plan (decided 28 Oct): normal speed first, optimise there, then faster in small steps.**
1. One short check lap at `v_max:=0.06` (does it steer the right way, does it stop).
2. **Normal speed `v_max:=0.12`** (the sim default): tune the detection (step 5) and the
   controller until it does full laps with 0 line crossings, several in a row. If it weaves
   on straights: `lookahead` up (`ros2 param set /lane_follower lookahead 0.35`); if it
   cuts the bends: `a_lat` down.
3. Only then a little faster, one step at a time, keeping a step only if its laps are
   clean: `v_max:=0.14` → `0.16` → `0.18` …, and `a_lat:=0.06` → `0.08` → `0.10` for the
   bends. If a step gives crossings, go back to the previous one. (Fast mode in the sim was
   `v_max:=0.22 a_lat:=0.20`; on the real robot it is the end point, not the start.)

Count the line crossings and time each lap; record each setting with
the bag command of step 3 (with the setting as name) and write it in the lab notes. Start the bag in a terminal that
sourced `install/setup.bash`, otherwise `/lane` (our own message type) is not recorded.

**Speed (10 Nov):** on this track the lap time is set by `a_lat`, not by `v_max` (see "What we
already know"). Fastest clean laps so far:
```bash
ros2 launch autorace_lane lane_following.launch.py profile:=real v_max:=0.14 a_lat:=0.05
```

| v_max / a_lat | Laps | Result |
|---|---|---|
| 0.12 / 0.04 | 99.8 / 103.5 / 101.9 s | clean (demo) |
| 0.14 / 0.04 | 99.3 s | clean, not faster |
| 0.14 / 0.05 (ExposureValue 0) | ~103 s driving | 3 wall stops + lane lost 6.7 s (yellow overexposed) |
| **0.14 / 0.05 (ExposureValue -1.0)** | **82.1 / 84.1 s** | no lane loss; 0.6 s wall stop, stuck in lap 3 |
| 0.14 / 0.06 (ExposureValue 0) | < 1 lap | wall stop (too wide in the sharp right bend) |
| **0.16 / 0.06 (ExposureValue -1.0)** | **75.0 s** (1 lap) | no lane loss, no lane 0.0 %; lap 2: wall stop at the leaning panel (0.19 m; lap 1 passed at 0.29 m) |
| 0.20 / 0.08 (ExposureValue -1.0) | < 1 lap | too fast: enters a right bend at 0.20 m/s, turns in too late, runs 18-22 cm wide onto the yellow line → wall stop; detection still fine (the controller is the limit) |

## 7. Demo video

- Best setting from step 6, 3 clean laps in a row.
- Phone video of the robot (whole track if possible) + screen recording of `/lane/debug`
  (OBS) + a bag. Note the lap times (stopwatch).

## 8. Write down (lab notes, one file per day)

Copy into `docs/lab_notes/<date>.md`: measured lane width, mount_x / mount_z / mount_pitch, final
colour parameters, speeds tried with crossings and lap times, problems, bag names.

## Troubleshooting

| Problem | What to do |
|---|---|
| `image WxH does not match the camera model` | camera started at another size: restart it with width 640, height 480 (or pass the matching `calibration_file:=`) |
| `lane lost` / `none` often in the bright bends, yellow pale in `/lane/debug` | camera `Saturation` not set: `ros2 param set /camera Saturation 1.5` |
| robot goes to the white side, parts of the white line yellow in the masks panel | `Saturation` too high for today's light: 1.5 instead of 2.0 |
| lane lost by the black panel after the tunnel, yellow almost white in `/lane/debug` | yellow overexposed: `ros2 param set /camera ExposureValue -1.0` |
| robot stops, `turtlebot3_node` missing from `ros2 node list`, no `/odom` | battery low: change it, restart the bringup |
| no `/lane` in a recorded bag | the bag terminal did not `source install/setup.bash` |
| robot does not move, state `obstacle` with nothing in front | lidar stopped publishing (`ros2 topic hz /scan` empty): restart the bringup |
| no `/camera/image_raw/compressed` | camera node on the robot stopped, or another ROS_DOMAIN_ID |
| top view lines converge / diverge on a straight | wrong mount_pitch: step 4 again |
| `width` always too large / small | wrong mount_z, or lane_width not set to the measured value |
| lines in pieces, `yellow only` / `none` often | lower `yellow_contrast` / `white_contrast` (step 5) |
| white line on reflections | raise `white_contrast` back, or `max_line_width` smaller |
| clock warning in the follower | harmless (arrival time used); sync the clocks if possible |
| state flips `following` / `memory`, robot slow | camera delay: compare `ros2 topic delay /camera/image_raw/compressed` with `ros2 topic delay /odom`; `fresh_age` must be above the camera delay (real profile: 0.9 s) |
| robot does not move, follower prints `state: obstacle (...)` | something < 0.20 m ahead on the lidar |
| robot does not move, `state: waiting for odom` | robot bringup not running (no TF odom → base_footprint) |
| robot weaves | lower v_max, larger lookahead |
