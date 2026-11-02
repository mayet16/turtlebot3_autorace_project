# autorace_lane (T04–T07)

Part I lane following: camera image → bird's-eye view → yellow/white lane detection → control.

## T04: bird's-eye view (`birdseye` node)
```bash
ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect        # tab 1
ros2 launch autorace_lane birdseye.launch.py                               # tab 2 (opens the viewer)
# ROBOTIS wide-angle camera instead:
ros2 launch autorace_sim autorace_sim.launch.py                            # tab 1
ros2 launch autorace_lane birdseye.launch.py profile:=sim_burger_cam       # tab 2
```
Output: `/birdseye/image` (top view, 5 mm per pixel, 0.10–0.80 m ahead, ±0.40 m sideways) and
`/birdseye/debug` (camera image with the viewed area outlined in red, plus the top view with a 10 cm grid).

How it works:
1. A metric grid is laid on the floor in front of the robot, in `base_footprint`.
2. For each cell, the camera model (`camera_models.py`) gives the image pixel that sees it. It
   uses the camera pose (from TF or from parameters) and the lens model.
3. This lookup table is computed once (2–10 ms). Each frame is then one `cv2.remap` (0.1–0.2 ms).

| Profile (`config/`) | Camera model | Camera pose |
|---|---|---|
| `sim_pi_cam_rect` | pinhole from `/camera/camera_info` | TF |
| `sim_burger_cam` | Gazebo wide-angle lens from the autorace_sim preset (its camera_info is wrong) | TF |
| `real` (draft, finished in T10) | pinhole + distortion from `config/calibration/tb3_camera_800x600.yaml` (raw images are fine: undistortion is part of the map) | parameters `mount_*`, can be changed live: `ros2 param set /birdseye mount_pitch 0.35` |

Compared with ROBOTIS, whose extrinsic calibration is a homography tuned by hand in rqt, our
map comes from geometry. It is exact for any lens and gives pixels in metres. The lane width
and look-ahead in T05–T06 can therefore be set in metres.

Tests (`colcon test --packages-select autorace_lane`):
- a floor point lands in its cell, for 3 lenses and 2 tilts;
- a straight floor line stays straight within 2 cm, including through the distorted real lens;
- the quaternion and mount-pose conventions agree;
- flake8 passes.

## T05: lane detection (`lane_detector` node)
```bash
ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect        # tab 1
ros2 launch autorace_lane lane_detection.launch.py                         # tab 2 (viewer)
ros2 run turtlebot3_teleop teleop_keyboard                                 # tab 3, drive around
```
`lane_detector` extends `birdseye`, so it uses the same camera model, pose and view. It publishes:
- `/lane` (`autorace_interfaces/Lane`):
  - status (none / yellow / white / both) and confidence;
  - lateral offset, heading and curvature at the robot, and the measured lane width;
  - the centre path and the points of both lines.
- `/lane/path` (`nav_msgs/Path`, for RViz).
- `/lane/debug`: camera | top view with the lines (magenta = yellow, blue = white, green = centre) | masks.

Method (`detection.py`; parameters in `config/lane.yaml`, all can be changed live with `ros2 param set /lane_detector …`):
1. **Masks that adapt to the light.** A line is a thin strip brighter than the road around it:
   `V − median(V over 10 cm)` must exceed a threshold. Yellow also needs the right hue and
   saturation; white needs low saturation. `mask_mode:=hsv` gives fixed thresholds like ROBOTIS,
   for comparison. White areas wider than 4.5 cm (the construction blocks) are removed.
2. **Line walker.** Each line is followed from the nearest visible point outwards in 2 cm steps.
   A mean-shift step keeps it on the middle of the line. It works in any direction (hairpins)
   and crosses gaps up to 12 cm (dashed lines). Each step only reads a small window, so a frame
   takes about 5 ms.
3. **Centre.** Each line is shifted by half a lane width. Where the two estimates agree they are
   averaged; where they disagree (junctions), `prefer_line` is followed. The offset and heading
   at the robot come from a circle or line fit of the nearest 30 cm, continued back to x = 0.
   Each line is first walked both ways from its first point and put in the travel direction
   (yellow on the robot's left, white on its right) when the robot is clearly beside it
   (`two_way`, `orient_lines`, `side_margin`): in tight bends a line crosses the view sideways,
   and walked the wrong way the centre would land on the neighbouring road (lane optimisation,
   28 Oct: S-curve 3 → 0 line crossings).
4. **Optional white balance** (`white_balance: true`): grey-world on the floor pixels, for a
   camera with a colour cast (keeps the white lines unsaturated).

Tests: 24 unit tests on synthetic top views (straight, offset, heading, left/right curves, one
line missing, dashed line, a darker side, the construction block).

### Benchmark against ground truth (`lane_benchmark`)
`track_truth.py` reads the true yellow/white lines and the lane centreline, with its driving
direction, from the track texture. The benchmark teleports the robot to random lane poses
(offset σ 3 cm, heading σ 10°) and compares `/lane` with the truth.
```bash
ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect gui:=false
ros2 launch autorace_lane lane_detection.launch.py viewer:=false
ros2 run autorace_lane lane_benchmark --ros-args -p poses:=100 -p label:=test -p save_debug:=true
```
Results go to `~/autorace_ws/results/lane_benchmark/` (CSV, summary JSON, debug image per pose).
The main metric is the error of the detected **centre path** (position and direction) where
the camera sees it. Offset/heading "at the robot" are extrapolated into the area the camera
cannot see; in the 25 cm-radius corners they can be wrong even when the detection is right,
so they are only informative.

### Lane optimisation tools (`tools/` of the workspace)
```bash
tools/lane_bench.sh <label> [lane_following args, e.g. v_max:=0.22 a_lat:=0.20]
python3 tools/lane_offline.py results/lane_sets/s1_raw [name=value ...] [--perturb gain 0.5]
```
`lane_bench.sh`: detection on 100 random poses + closed loop from B and through the S-curve,
one row per run in `results/lane_bench/history.csv` (`SKIP_DET=1`: closed loop only).
`lane_offline.py`: re-runs the detector on images saved by `lane_benchmark -p save_raw:=true`
(seconds instead of a sim run; lighting/camera perturbations for robustness checks).

### Real robot tools (T10/T11, guide: `docs/lab_notes/REAL_ROBOT_GUIDE.md`)
```bash
python3 tools/mount_check.py --grab /camera/image_raw/compressed --lane-width 0.22 --mount-z 0.10
tools/record_bag.sh <name>
```
`mount_check.py`: camera tilt (`mount_pitch`) from the vanishing point of the two lines of a
straight lane, and height (`mount_z`) from the measured lane width; writes a bird's-eye check
image. Sim check: pitch error ≤ 0.02 rad, height ± 1 mm on a straight.
`record_bag.sh`: compressed camera, lidar, odometry, TF and our lane topics to `~/autorace_bags/`.
The lane follower uses the arrival time instead of the image stamp when the two differ by more
than `max_clock_skew` (0.5 s): robot and lab PC clocks not synchronised.

## T06: lane following (`lane_follower` node)
```bash
ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect missions:=none    # tab 1
ros2 launch autorace_lane lane_following.launch.py                                    # tab 2
ros2 param set /lane_follower enabled false        # stop (true: resume)
ros2 param set /lane_follower v_max 0.15           # faster
ros2 launch autorace_lane lane_following.launch.py v_max:=0.22 a_lat:=0.20   # fast mode
```
`missions:=none` removes every mission object (signs, traffic light, bar, barriers, tunnel,
parked robot), so only the lane is left (see `autorace_sim` → Missions). The lane follower alone
does not handle the missions: in the full world it runs the red light and drives into the
closed bar (T08.0 baseline). The painted lines end at the tunnel entrance, so there it stops
with `lane lost`.

The mission manager (`autorace_missions`, T08) commands the follower on `control/command`
(`DriveCommand`). The modes:
- **Follow**, with any of these options:
  - a speed limit;
  - a minimum speed: `min_speed` skips the confidence slow-down, e.g. to cross the stop line during a green phase;
  - **one line only**: `line` = yellow or white, e.g. for a branch of the intersection (T08.3). The centre is that line shifted half a lane (`lane_width` 0.22 m) to the inside. The line is first oriented so that the robot is on the lane side of it (right of the yellow, left of the white), because the detector may walk a line that crosses in front of the robot from either end (`control.one_line_centre`).
- **Stop.**
- **Drive with the mission's own Twist** (`control/mission_cmd`).

With no command for 1 s, the follower is plain lane following again.

Method (`control.py`; parameters in `config/control.yaml`):
- **Pure pursuit** towards a point of the centre path at the look-ahead distance
  `Ld = (L0 + k·v) / (1 + c·κ_path)`. The point is shorter in tight curves (less corner
  cutting) and longer when faster (stable). Turn rate `ω = v · 2y/Ld²`.
- **Speed:** `v = min(v_max, √(a_lat/κ_path), ω_max/|κ|)`, using the sharpest curve in the next
  45 cm, so the robot slows down *before* a curve. It is lower when the detection confidence is
  low, and the acceleration is limited.
- **Path memory in the odom frame:**
  - The camera does not see the floor right in front of the robot, so the path seen a moment
    ago is joined in front of the new one. This gives pure pursuit a near target in tight curves.
  - Commands are computed at 20 Hz from the current robot pose, which compensates the camera
    delay.
  - If the lane is lost, the robot drives on the remembered path for 0.8 s at half speed, then
    stops.
- **Safety:** it stops if the lidar sees something closer than 20 cm in front (±20°), and it
  drives at most `near_speed` (0.12 m/s) while something is closer than 0.70 m within ±60°
  (only matters in fast mode: barriers, bar, tunnel walls; full laps 2/6 → 5/6 at v_max 0.22).
- `stamped:=true` publishes `TwistStamped` (Jazzy sim); `false` publishes `Twist` (Humble robot).
  The launch file chooses from the profile.

### Closed-loop evaluation (`lane_monitor`, sim only)
Uses the true robot pose (`/ground_truth/pose`, from a pose-publisher plugin added to the
simulated robot) and the track ground truth. It measures:
- the cross-track error (RMS, max);
- lane departures (the robot centre crosses a line);
- the distance and speed.

It writes a CSV, a summary and a plot of the path on the track (green → red with the error),
plus a video of the detector view with `video:=true`.
```bash
ros2 run autorace_lane lane_monitor --ros-args -p duration:=120.0 -p label:=run1 -p video:=true
```
