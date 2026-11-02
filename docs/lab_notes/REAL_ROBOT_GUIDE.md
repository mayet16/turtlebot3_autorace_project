# Real robot lab guide: lane following (T10/T11)

Goal of the lab days: lane following on the real TurtleBot3 Burger in the arena, then the demo
video for the presentation. Lane following only: the missions stay off on the robot
(`config/missions_real.yaml` = none).

Commands marked **[robot]** run on the TurtleBot3 (Raspberry Pi, `ssh`), **[lab PC]** on the lab
computer (Ubuntu 22.04, ROS 2 Humble). Robot start-up and camera commands are the same as in
Module 5 (`Module 5 perception-exercise-solution/perception_ws/LAB_REAL_ROBOT.md`).

## What we already know

| What | Value | Source |
|---|---|---|
| Camera | `camera_ros`, 800x600, wide lens (~93°), strong barrel distortion | Module 5 lab |
| Calibration | fx = fy = 380.6 px, k1 = -0.33, RMS 0.184 px; `config/calibration/tb3_camera_800x600.yaml` | Module 5 lab |
| Lane width (arena) | **0.28 m** (sim 0.22) | tape, 2 Nov |
| Camera tilt and height | **pitch -0.070 rad, mount_z 0.106 m** (ruler said 0.13 m; 0.106 makes the lane come out 0.28 m) | mount_check + live sweep, 2 Nov (`2026-11-02.md`) |
| Our sim camera | horizontal, 0.093 m high: very close to the real one | `autorace_sim/config/cameras.yaml` |
| Real line colours | yellow H 23-31, S 95-238, V 43-179; white S 7-39; floor V ≈ 27 (lights off) | our 22 labelled images |
| Real line contrast | **weaker than in the sim**: with the sim thresholds (contrast 40/50) the masks keep only 20-30 % of the real line pixels; contrast 20 doubles yellow at 94 % precision | 22 labelled images, 28 Oct (approximate: mount of that folder unknown) |
| Thresholds in use | yellow/white contrast 20/30, yellow_s_min 100 (80 took the beige track edge) | 2 Nov |
| Camera delay | **images arrive 0.45-0.6 s after their stamp** (odom/scan 0.07 s); the follower trusts the stamps for `profile:=real` (`fresh_age 0.9`, `memory_time 1.5`, `max_clock_skew 1.5`) | 2 Nov |
| Best so far | v_max 0.12 / a_lat 0.04: lap 92.7 s; slight contact with the yellow line before the tunnel | 2 Nov |
| Risk | window reflections on the glossy floor are bright and grey like white lines | dataset images |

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
ros2 run camera_ros camera_node --ros-args -p format:='RGB888' -p width:=800 -p height:=600
```
**Tried 2 Nov afternoon, not used: keep 800x600.** 400x300 cut the delay to 0.04 s, but it is
not the same view (mount_check: pitch +0.019 / z 0.129 instead of -0.070 / 0.106, so another
sensor area), and the yellow line in the bright bends came out washed out (S median 67 < 100):
the robot lost the line in the bends and drove at the wall. Values in `real.yaml` comments.
Old note, for reference:

**Lower resolution (professor, 2 Nov: allowed) to cut the camera delay** (0.45-0.6 s at 800x600):
start the camera at 400x300 (same 4:3 view, a quarter of the data):
```bash
ros2 run camera_ros camera_node --ros-args -p format:='RGB888' -p width:=400 -p height:=300
```
Our detector scales the 800x600 calibration to the image size by itself (log: `calibration
scaled to the image size`). Two checks before driving:
1. Delay: `ros2 topic delay /camera/image_raw/compressed` (was 0.45-0.6 s) vs `/odom` (0.07 s).
2. No crop: robot on the straight, `python3 tools/mount_check.py --grab /camera/image_raw/compressed
   --lane-width 0.28 --out ~/mount400`. It must give about the same pitch (-0.07) and height
   (0.106) as at 800x600. If not, the camera crops the sensor at 400x300: try 640x480, or
   recalibrate with the checkerboard at the new size.
If the delay drops below ~0.25 s, `fresh_age` / `memory_time` can stay as they are (they only
accept older images, they do not slow anything down).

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
colcon build --symlink-install --packages-select autorace_interfaces autorace_sim autorace_lane autorace_missions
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
tools/record_bag.sh teleop_lap          # terminal 1 (Ctrl-C to stop)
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
   python3 tools/mount_check.py --grab /camera/image_raw/compressed \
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
`tools/record_bag.sh <name>` and write it in the lab notes.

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
| `image WxH does not match the camera model` | the camera was started at a size that is not 4:3 (any 4:3 size, e.g. 400x300, is scaled automatically): restart it at 400x300 or 800x600 |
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
