# Report notes

After each task, add the method, the results (numbers), the figure/video paths and the sources
used. This becomes the documentation and the defense slides.

| Date | Task | Method | Result | Figures / media | Sources |
|---|---|---|---|---|---|
| 24 Oct 2026 | T03 | AutoRace 2020 track ported to Gazebo Harmonic (Module 5 script). The robot SDF is generated at launch from the ROBOTIS burger_cam with a camera preset: `burger_cam` (stock wide-angle) or `pi_cam_rect` (lab camera, rectified: P matrix of the 800x600 calibration ×0.5 → 400x300, fx 190, hfov 93°). Camera mount published as TF. | Headless runs: both presets give images and camera_info (pi_cam_rect K = calibration), TF base_footprint→camera_rgb_optical_frame correct, cmd_vel 0.1 m/s for 4 s → odom +0.41 m, camera ~25 Hz. Finding: Harmonic does not render `<distortion>` (undistorting the sim image bends straight edges), so real images will be rectified before processing. 6/6 unit tests pass. | docs/figures/T03_camera_presets.png | ROBOTIS turtlebot3_simulations (models, burger_cam), SDFormat camera spec |
| 24 Oct 2026 | T04 | Bird's-eye view by inverse perspective mapping from geometry, not a hand-tuned homography: a 5 mm floor grid (0.10–0.80 m ahead, ±0.40 m) is projected into the image with the lens model (pinhole + distortion, or the Gazebo wide-angle model) and the camera pose from TF (sim) or measured mount parameters (real). This gives a lookup table, and each frame is one cv2.remap. Node `birdseye`, profiles sim_pi_cam_rect / sim_burger_cam / real (draft). | At the start pose, both sim cameras give the same top view: lines at y = +0.112 / −0.111 m, lane width 0.220–0.225 m, max difference between the two lenses 5 mm (1 px) over 0.25–0.55 m. Lines are parallel. Map build 2–10 ms, warp 0.10–0.16 ms/frame. Visible floor area: pi_cam_rect 74 % (pitch 0 → floor visible from ~0.23 m), burger_cam 100 %. 12/12 unit tests pass (round trip for 3 lenses × 2 tilts; straight line ≤ 2 cm through the real distorted lens). | docs/figures/T04_birdseye_both_cameras.png | OpenCV projectPoints/remap; ROBOTIS AutoRace extrinsic calibration (homography) as the comparison |
| 24 Oct 2026 | T05 | Classic lane detector on the bird's-eye view: adaptive colour masks (local contrast V − median over 10 cm, plus hue/saturation; fixed-HSV mode kept for comparison), white top-hat against blocks, line walker with mean-shift centring (any direction, crosses 12 cm gaps), both centre estimates fused geometrically (projection, agreement test, `prefer_line` at junctions). Offset/heading/curvature at the robot from a circle or line fit. New message `autorace_interfaces/Lane`. Ground truth from the track texture (lines, centreline + driving direction via distance transforms); benchmark node teleports the robot to random lane poses (σ 3 cm, 10°). | Synthetic tests: offset error ≤ 2 mm, heading ≤ 1°, curvature r = 0.5 m → 1.98 1/m; adaptive masks keep both lines on a 3× darker side where fixed HSV loses one. Detection 3–11 ms/frame (median 7) in the node. Sim benchmark, 100 random poses each, centre-path error (median): **burger_cam 1.9 cm / 5.7°**, lane found 94 %, within 5 cm and 15°: 66 %, wrong lane 10 %; **pi_cam_rect (pitch 0) 2.8 cm / 7.6°**, found 88 %, within 5 cm and 15°: 56 %, wrong lane 12 %. Failures: tunnel (no visible lines), junctions/parking (other road's line taken), short visible lane in 25 cm corners. Findings: (1) with pitch 0 the pi_cam only sees the floor from ~0.25 m, so the lane at the robot must be extrapolated; offset/heading at the robot are not reliable in tight corners (heading MAE ≈ 30° even when the path is right); the controller (T06) must use the path ahead. (2) A texture-mapping check (OpenGL v-flip?) was done; the flips were ruled out, and the heading gap was explained by curvature ahead. | docs/figures/T05_detection_example.png, docs/figures/T05_benchmark_examples.png, docs/results/T05_benchmark_*.json | ROBOTIS detect_lane (HSV + auto lightness) as the reference; mean shift (Comaniciu & Meer 2002); Kasa circle fit |
| 24 Oct 2026 | T06 | Lane follower: pure pursuit on the detected centre path, look-ahead Ld = (0.28 + 0.6 v)/(1 + 0.25 κ_path) in [0.12, 0.45] m; speed v = min(v_max, √(a_lat/κ_path), ω_max/|κ|) × confidence factor, rate-limited; centre path stored in the odom frame and joined to the remembered nearer part (the camera does not see the first ~0.25 m), commands at 20 Hz from the current pose (delay compensation); 0.8 s memory when the lane is lost; lidar stop at 0.2 m. Detector fixes found in closed loop: walker starts along the local line direction (hairpins); the two lines must agree over ≥ 15 cm, otherwise the longer one is followed. Sim additions: `/ground_truth/pose` (PosePublisher plugin), `missions:=false` world (no level-crossing bar, tunnel, barriers; the converted bar never lifts), `lane_monitor` (true cross-track error, line crossings, path plot, debug video). | Lanes-only world, v_max 0.12 m/s (mean 0.07–0.08). **Lab camera model (pi_cam_rect, pitch 0), from B: 11.5 m in 164 s to the end of the track, 0 line crossings, min clearance 2.8 cm**, cross-track RMS 4.0 cm (inflated by the ambiguous reference near the parking junction). From D: 4.4 m to the end, RMS 3.1 cm, 0 crossings. burger_cam: B 9.6 m in 120 s (time limit), D 4.5 m RMS 2.9 cm, 0 crossings. Section A (start → oval intersection): 3–5 m, then the wrong branch at the intersection (needs the sign mission, T08); the lab camera also cuts the S-curve before it (3 crossings). Detection benchmark after the T06 changes: same as T05 (within noise), slightly fewer misses. | docs/figures/T06_lane_following_lab_camera_B.png, T06_lane_following_burger_cam_D.png, T06_section_A_intersection.png, media/videos/T06_lane_following_lab_camera_B_debug.mp4 (not in git), docs/results/T06_*.json | Pure pursuit (Coulter 1992) |
| 28 Oct 2026 | Lane optimisation, step 1: benchmark | One command `lane_bench.sh <label> [lane_following args]`, lanes-only world, lab camera model, headless: (1) detection on 100 random lane poses (seed 1, σ 3 cm / 10°): lane found, centre path within 5 cm and 15° of the true centreline, wrong lane (path > 10 cm from the centre on average), median path error; (2) closed loop from B to the end of the lines (180 s): line crossings, cross-track RMS, min line clearance, mean speed; (3) closed loop from the start line through the S-curve (45 s). One row per run in `results/lane_bench/history.csv`. | **Baseline (v_max 0.12): found 91 %, within 5 cm / 15°: 63 %, wrong lane 12 %, median 2.6 cm / 7.3°; B: 11.5 m in 162 s, 0 crossings, RMS 4.2 cm, clearance 3.5 cm, 0.074 m/s; A: 3 crossings in the S-curve (corner cut onto the oval's line, clearance 0).** Same as T05/T06 within noise. | docs/results/lane_opt/base_v012_bench.json, results/lane_bench/base_v012_{A,B}_path.png (not in git) | — |
| 28 Oct 2026 | Lane optimisation, step 2: line orientation (detection) | Offline tuning set: the benchmark node can now save the raw camera image and camera model per pose (`save_raw`) and take poses from a file (`poses_file`); `lane_offline.py` re-runs the detector on the saved images and scores them in seconds (agrees with the sim: within 57 vs 59 %, wrong lane 15 vs 14 %). Sets: random poses seed 1 (100) and seed 2 (96, as a check against over-tuning), and 65 poses of the failed S-curve run. **Cause of the S-curve crossings:** in tight bends a line crosses the top view sideways; the walker went along it in the wrong direction and the lane centre (line shifted half a lane to its inside) was put on the outer side, on the neighbouring road. **Fix:** walk both ways from the first point; orient each line in the travel direction (yellow on the robot's left, white on its right), only when the robot is ≥ 5 cm beside the line (a line straight ahead keeps the walked order), and keep it from the point nearest to the robot; the recovery search uses the half-image mask only to find the start, then walks on the full mask. | **Offline (seed 1 / seed 2 / S-curve): wrong lane 15 → 10 %, 18 → 7 %, 15 → 6 %; within 5 cm/15°: 57 → 58 %, 49 → 55 %, 66 → 78 %. Sim benchmark: wrong lane 12 → 10 %, S-curve run 3 → 0 line crossings (RMS 4.3 → 1.9 cm, min clearance 0 → 7.4 cm), B 0 crossings, RMS 4.2 → 3.6 cm, clearance 3.5 → 6.3 cm.** Remaining wrong-lane poses are at junctions and mission areas (construction entrance with the double-wide road, parking entrance, T-junctions where the true centreline is ambiguous). 38/38 lane tests (3 new). | docs/results/lane_opt/orient2_v012_bench.json | — |
| 28 Oct 2026 | Lane optimisation, step 3: speed | Closed-loop part of the benchmark (B to the end of the lines, start → S-curve 45 s) with the new detector, raising v_max and the lateral-acceleration limit a_lat of the curve speed v ≤ √(a_lat/κ) (new launch argument `a_lat:=`). Defaults not changed yet (missions were tuned at 0.12 m/s; the real robot starts slow). | **All settings 0 line crossings.** B (11.8 m): v_max 0.12 / a_lat 0.04: 164 s, 0.074 m/s, RMS 3.6 cm, clearance 6.3 cm; 0.16 / 0.06: 132 s; 0.20 / 0.08: 124 s; 0.22 / 0.10: 119 s; 0.22 / 0.14: 111 s; **0.22 / 0.20: 97 s (3 runs: 95–101 s), 0.13 m/s, RMS 4.3–4.4 cm, clearance 5.5 cm**; 0.22 / 0.30: 93 s (saturates: v_max 0.22 is the TurtleBot3 limit, and the confidence factor slows down where only one line is seen). Start → S-curve in 45 s: 3.2 m → 7.2 m, 0 crossings, clearance 6.3 cm. **B is 41 % faster with the same safety (0 crossings).** | docs/results/lane_opt/v0*_bench.json | — |
| 28 Oct 2026 | Lane optimisation, step 4: robustness (lighting, camera) | Offline set seed 1 (100 sim images), perturbations applied to the camera image (`lane_offline.py --perturb`): gain 0.3/0.5/1.6, gamma 0.6/1.8, colour cast (B, R × 1 ∓ a), Gaussian blur σ 2 px, noise σ 12, dark band (shadow) × 0.4; adaptive masks vs fixed HSV (ROBOTIS). New option `white_balance` (grey-world on the floor: the darker 70 % of the top-view pixels; lines left out of the mean). Real colours: HSV of the labelled line pixels of our 22 lab images (lights off). | Lane found, adaptive / fixed HSV: normal 91 / 92 %; gain 0.5: 92 / 64 %; gain 0.3: 91 / (fails); gamma 1.8: 93 / 87 %; blur: 91 / 83 %; shadow band: 91 / 75 %; noise: 93 / 93 %. **Both fail with a colour cast (65 %): white lines become saturated.** Grey-world white balance: casts ±0.25 and 0.4 → 78–81 %, normal light unchanged (91 %); off by default until checked in closed loop. **Real arena colours fit the thresholds:** yellow H 23–31 (range 15–40), S 95–238 (> 80); white S 7–39 (< 60), V median 144 vs floor 27; weak point: dim far lines with lights off (V 43–56, close to the contrast threshold). 39/39 lane tests. | — | Grey-world (Buchsbaum 1980) |
| 28 Oct 2026 | Lane optimisation, step 6: real-robot preparation (T10) | **Mount check** `mount_check.py`: robot on a straight lane; the yellow and white lines are fitted in the undistorted image (colour + white top-hat, iterative inlier refit to drop bends), their vanishing point gives the camera tilt pitch = atan(−y_v) and the robot heading; the line distance on the floor for a 1 m high camera gives the height from the measured lane width; check image = bird's-eye view with the result. **Clock guard** in the lane follower (image stamps from the Pi's clock: arrival time used if they differ > 0.5 s, else the controller's path age is wrong). `record_bag.sh`. Static check that the code is Python 3.10 (Humble) compatible. **Smoke test** of `profile:=real` with the professor's real images published as the compressed camera stream. **Real-image check of the masks**: our 22 labelled real images (lights off), label polygons warped into the bird's-eye view, share of the true line pixels passing each test. Guide for the lab: `docs/lab_notes/REAL_ROBOT_GUIDE.md`. | Mount check in the sim (pi_cam_rect, true pitch 0 / 0.20 / 0.35 rad, height 0.093 m): on a straight −0.009 / – / 0.348 rad and 0.092 / – / 0.093 m; with a bend 0.5 m ahead (start pose) +0.02 rad (−0.019, 0.204, 0.356). On the dataset (`bag_lights_on/000005`, near-straight): pitch ≈ −0.05 rad (camera about horizontal), height ≈ 0.10 m if the lane is 0.22 m: close to our sim camera (horizontal, 0.093 m); to be measured on our robot. Real profile: runs on 800×600 real images (bird's-eye map 88 % of the floor area visible), but with the sim thresholds lane found in only 21/60 frames. Masks on the labelled real images (approximate, mount of that folder unknown): yellow pixels kept 20 % (contrast test passes 35 %), white 27 %; contrast threshold 20: yellow 35 % at precision 94 %, white 46 % at precision 45 % (window reflections on the glossy floor). → On the robot: lower yellow_contrast / white_contrast, watch reflections. 39/39 lane tests pass; short sim drive unchanged (0 crossings). | docs/lab_notes/REAL_ROBOT_GUIDE.md | vanishing point camera calibration (Hartley & Zisserman, ch. 8) |
| 2 Nov 2026 | T10 / T11 (lab) | **Mount:** `mount_check.py` on a straight (lane width 0.28 m by tape) → pitch -0.083 rad, height from the lane width 0.106 m (ruler 0.13 m: would give 0.342 m lanes); live pitch sweep -0.06…-0.12 → -0.070 (width closest to 0.28, lines most parallel). **Detection:** real thresholds yellow/white contrast 20/30, yellow_s_min 100 (beige track edge). **Camera delay:** images arrive 0.45-0.61 s after their stamp while /odom and /scan take 0.07 s; follower made to trust the stamps (odometry compensates): `fresh_age` parameter (0.25 → 0.9 real), memory_time 1.5, max_clock_skew 1.5, real profile only. | Straight: `both` 100 %, width 28.6-28.8 cm. Hand-pushed lap: `both` 97 % on straights, 39 % in bends (inner line out of view). Drive v_max 0.06 before the fix: 0.024 m/s, following↔memory flicker, 2× lane lost; after: 100 % following, 0.048 m/s. **v_max 0.12 / a_lat 0.04: 2 laps, lap 92.7 s (6.74 m), 0.079 m/s median, no weaving; slight contact with the yellow line before the tunnel.** | – (mount images and the teleop bag were not kept) | – |
| 2 Nov 2026 | T11 prep: lower camera resolution | Professor allows a lower camera resolution at bringup to cut the 0.45-0.6 s camera delay. The bird's-eye node now scales the 800x600 calibration when the image has the same 4:3 view (`Pinhole.scaled`: fx, fy × s, c' = (c + 0.5)s − 0.5, distortion unchanged); `mount_check.py` uses the same scaling and checks that the camera does not crop (same pitch / height as at 800x600). Test: scaled camera projects every direction to the scaled pixel. | Real profile on the professor's real images (bag_lights_on) published at 400x300 vs 800x600: both lines 66 % vs 66 % of the messages (same detection with a quarter of the data). 40/40 lane tests. Delay at 400x300 to be measured in the lab. | docs/lab_notes/REAL_ROBOT_GUIDE.md (step 1) | – |
| 2 Nov 2026 | T11: lower resolution reverted | 400x300 tried on the track (lab, afternoon) and reverted to 800x600. Calibration scaling removed from the code (`Pinhole.scaled`, auto-scaling in the bird's-eye node and in `mount_check.py`, its test): the 400x300 mode is another sensor area, so a scaled 800x600 calibration is wrong for it, and the node again refuses an image of the wrong size instead of using wrong geometry silently. | 400x300: delay 0.04 s (800x600: 0.45-0.6 s), but pitch +0.019 / z 0.129 instead of -0.070 / 0.106, yellow washed out in the bright bends (S median 67 < yellow_s_min 100), lane lost 23 % of messages, robot drove at the wall. Kept: 800x600 values in real.yaml, camera-delay fix (fresh_age 0.9, memory_time 1.5, max_clock_skew 1.5). | – | – |
| 9 Nov 2026 | T11 (lab): fixes, yellow touch, camera 640x480 | **Morning:** lidar too-close fix (LDS returns 0.09-0.11 m below range_min for objects right in front; ≥ 2 such readings ahead now count as an obstacle), lookahead 0.32 on the real robot, lens-fold fix (rays past the fold of the distortion polynomial rejected), yellow_s_min 60. **New mount** from mount_check (-0.024 / 0.122) tested live. **Yellow touch before the tunnel** analysed offline: the detector and the controller re-run on the bag reproduce the robot's commands exactly. **Camera 640x480** (professor: lower resolution against the 0.5-1.0 s image delay at 800x600). **No new calibration:** 640x480 is almost the same picture, only smaller (640x480 reads 2560x1920 of the sensor, camera_ros `ScalerCrop` [16, 0, 2560, 1920]; 800x600 the full 2592x1944, 23 Nov), so the 800x600 calibration is scaled by 0.8 (accurate to about 1 %) (fx, fy × 0.8, c' = (c + 0.5)·0.8 − 0.5, distortion unchanged) → `tb3_camera_640x480.yaml`, now the launch default; check: mount_check on the same straight -0.018 / 0.125 at 640x480 vs -0.024 / 0.122 at 800x600 (0.3° / 3 mm), so the 2 Nov mount is kept (400x300 on 2 Nov was another sensor area: +0.019 / 0.129). **Camera `Saturation` 2.0** (libcamera control of camera_ros): the 640x480 mode gives paler colours (yellow S 61 instead of 120), so faded yellow fell below yellow_s_min 60 and into the white mask; raising the colour in the camera keeps the cloned detector thresholds (lowering them towards the white line, S up to ~25, still left 15 % no lane offline). | New mount: worse (laps 107 s, stuck twice at the outer wall in a right bend), not used. Yellow touch: at the end of the long right bend the yellow is washed out by the light (S 16-45, hue 30; white line S 2-15), lands in the white mask and is taken as the white line ("white only", centre 14 cm too far left) → controller steers left (w +0.63) onto the yellow (7.7 cm); white_s_max 40 removes it offline (both laps) without other changes; not kept (professor: touching is fine if the robot does not fail). **Camera comparison** (2 laps, v_max 0.12, same mount and lights): 800x600 (run B) laps 86.7 / 92.8 s, no stop, no lane 0 %, yellow S 120, faded frames 14 %, closest to yellow 10.6 cm, delay 0.54 s; 640x480 at Saturation 1.0: 1 lap 146 s, 7 lane-lost stops, no lane 23 %, yellow S 61, faded 46 %, delay 0.09 s; **640x480 + Saturation 2.0: laps 98.0 / 95.0 s, no stop, no lane 1.9 %, yellow S 145, faded 4 %, closest to yellow 10.5 cm, delay 0.07 s** (8× less delay, same clean laps, ~5 % slower). Robot side unstable in the afternoon (camera stalled 3×, lidar 1×, low battery). | Bags `20261109_114019_lensfix_2laps_012` (run B), `20261109_150333_nov2mount_cam14hz_2laps_012` (yellow touch), `20261109_173023_cam640_wsmax40_2laps_012`, `20261109_174534_cam640_sat2_2laps_012`; screen recordings ~/Videos/Screencasts (9 Nov 15:02, 17:30, 17:45); comparison table in docs/lab_notes/REAL_ROBOT_GUIDE.md | libcamera controls (camera_ros parameters) |
| 10 Nov 2026 | T11 (lab): final laps, camera colour, speed | Same code as 9 Nov (640x480, cloned detector thresholds). **Camera colour:** with 10 Nov's light, `Saturation` 2.0 coloured the brightest parts of the white line (S up to ~100, hue 16-18) → partly in the yellow mask → robot to the white side in the S-bend; live colour measurement on the start straight → `Saturation` 1.5 (white S median 62 → 24, yellow ~180). **Exposure:** by the black panel after the tunnel the auto exposure clips the yellow (V 250-255, S ~50) → lane lost 2.8 s / 6.7 s; robot placed at that spot, `ExposureValue` 0 / -0.5 / -1.0 / -1.5 measured → -1.0 (clipped 47 % → 2 %, S 103 → 132). **Speed:** v = min(v_max, sqrt(a_lat/κ_path), ω_max/\|κ\|) × (0.5 + 0.5·confidence); speeds while following compared from the bags. | **Demo, 0.12 / 0.04, Saturation 1.5:** 3 laps 99.8 / 103.5 / 101.9 s, no stop, lane lost 0.8 s (left hairpin, bridged by the path memory), no lane 0.9 %, closest to the yellow line 9.9 cm, image delay 0.11 s. **Speed:** v_max 0.12 → 0.14 at a_lat 0.04: same mean speed (0.061 m/s), lap 99.3 s (track curvy, usually one line seen → ×0.8); a_lat 0.05: +8 % mean speed, +15 % in bends; a_lat 0.06: too wide in the sharp right bend (wall stop). **Fastest, 0.14 / 0.05 + ExposureValue -1.0:** 2 laps **82.1 / 84.1 s (-18 %)**, no lane loss, no lane 0.1 %, faded yellow 3 %, closest to yellow 10.8 cm, delay 0.07 s; limit: a wall panel leaning into the sharp right bend (lidar stop at 0.19-0.20 m, stuck in lap 3). **Fastest lap, 0.16 / 0.06 + ExposureValue -1.0:** 1 lap **75.0 s (-9 % vs 82.1 s)**, no lane loss, no lane 0.0 %, faded yellow 0 %, closest to yellow 11.2 cm; lap 2 stopped by the leaning panel (0.19 m; lap 1 passed at 0.29 m) → detection is not the limit at these speeds, the lidar safety stop at that panel is. **0.20 / 0.08:** < 1 lap; enters a right bend at 0.20 m/s, turns in too late and runs 18-22 cm wide onto the yellow line → wall stop (the curve speed only drops once the bend is in the 0.45 m path preview, too late at 0.2 m/s) → fastest usable setting 0.16 / 0.06. Robot side: a low battery stopped `turtlebot3_node` once. | Bags `20261110_155135_final_3laps_640`, `20261110_170831_speed_014_alat005_ev1`, `20261110_173947_speed_016_alat006_ev1` (+ screen recordings, phone video; copies in the lab notes folder); tables in docs/lab_notes/REAL_ROBOT_GUIDE.md | libcamera controls (camera_ros parameters) |
| 12 Nov 2026 | Lidar stop: stopping distance | **Hard stop:** the follower commands zero speed while the lidar sees something closer than `stop_distance` 0.20 m within ±20° ahead (`too_close_points` 2 for objects closer than the lidar's range_min). Distance travelled after an object enters the 0.20 m zone, from the measured delays: lidar scan age up to 0.2 s (5 Hz) + Wi-Fi command delay ~0.3 s (odometry follows cmd_vel 0.3 s late, 9 Nov) + braking v²/(2·0.4 m/s²). | Stopping distance (table below): 0.12 m/s 8 cm, 0.16 m/s 11 cm, 0.20 m/s 15 cm of the 20 cm → the hard stop alone is enough up to 0.16 m/s (fastest usable); lab: stops at the wall panel and 0.17-0.19 m before the other robot, no contact (10 Nov). Limits: a Wi-Fi spike (2.4 s once, 9 Nov: ~15 cm rolled after the stop) and objects outside ±20°. **Sim recheck (45 tests pass):** v_max 0.12: found 91 %, centre error 2.36 cm, B 160 s, 0 crossings, RMS 3.63 cm, clearance 6.3 cm (9 Nov: 91 %, 2.37 cm, 164 s, 0, 3.64, 6.3); fast mode 0.22 / 0.20: B 98.1 s, 0 crossings, RMS 4.38 cm, clearance 5.5 cm; A 7.1 m in 45 s, 0 crossings (28 Oct: 97 s, 0, 4.3-4.4, 5.5; 7.2 m) → lane following unchanged. | – | – |
| 16 Nov 2026 | T11 (lab): final demo video | Same code and settings as 10 Nov (640x480, `Saturation` 1.5, `ExposureValue` -1.0, lookahead 0.32), v_max 0.16 / a_lat 0.06, on battery; detection-only check first (`drive:=false`), then the drive launch; wall panel in the sharp right bend held in place. Laps = returns to the start point in the odometry. | **Demo, 0.16 / 0.06:** 3 laps **73.7 / 75.3 / 77.1 s**, no stop (state "following" the whole time: no path memory, no lane loss, no obstacle stop), no lane 0.0 % (both 37.7 %, yellow only 46.5 %, white only 15.7 %), lane width median 28.6 cm, image delay 0.06 s (p95 0.08), lidar ahead min 0.22 m (10 Nov: stop at 0.19 m) → fastest usable setting confirmed over several laps (-26 % vs the 0.12 demo, ~101 s). Robot side: the camera was not found and the Pi dropped off the network after the battery swap (power at boot), fixed by reconnecting the battery and rebooting. | Bag `20261116_122133_demo_016_alat006` (+ screen recording, phone video; copies in the lab notes folder) | – |
| 23 Nov 2026 | T11 (lab): crop in the camera (experiment, not kept) | Professor's proposal: the camera sends only the floor band the detector uses. libcamera `ScalerCrop` [130, 1102, 2332, 842], `sensor_mode` 1296:972, 720x260, no code on the robot; calibration = the 800x600 one with the image centre moved by the crop (cx - 40, cy - 340). Driven at v_max 0.16 / a_lat 0.06, Saturation 1.0, `ExposureValue` -1.0. | Geometry correct (0.07 px from the 800x600 picture) and 59 % less Wi-Fi data (8.2 vs 20.2 Mbit/s). 3 full laps **79.9 / 78.0 / 89.4 s**, but **slower than 640x480** (demo 74.0 / 75.3 / 77.1 s, no lane 0.0 %, 29 Hz): camera 20 Hz (auto exposure lengthens the frames on the dark band), no lane 0.4 %, 3.0 s lidar stop at the wall panel, about 14 s crawl at a kinked line section in lap 3. Not a clean comparison: one run, Saturation 1.0 vs 1.5, lower battery, another robot on the track. **640x480 stays the default.** | Bag `20261123_100151_crop_016_alat006` (copy in the lab notes folder) | libcamera controls (camera_ros parameters) |
| 30 Nov 2026 | P2.6 / P2.6b (lab): U-Net on the real robot, maximum speed | Lab PC (i7-10700K, 8 cores / 16 threads, Humble): `lane_detector_dl` with the run 2 U-Net (512x192, ONNX Runtime 1.22.1, 8 threads), `detector:=dl`, same follower, camera 640x480 (`Saturation` 1.5, `ExposureValue` -1.0). Detection only first, then a check lap at v_max 0.06, then 3 laps per setting with a bag each; v_max raised to 0.22 m/s (TurtleBot3 Burger top speed), then a_lat in steps. Classic (Part I) at the best U-Net setting for the comparison. Clean = lane never lost, robot stays on the track. Bend speed limit of the controller: v = sqrt(a_lat / κ_path) = sqrt(a_lat × r). Battery 11.2-11.3 V for the fast runs. | **Detection time:** 35-38 ms/frame with lines in view (25 ms on near-empty masks), /lane 23.6-24.7 Hz from a 30 Hz camera (threads 4 / 12 / 16 slower: 49 / 42 / 40 ms; 320x128 model 21 ms, /lane 29.9 Hz, not needed). **U-Net laps (0 frames without a lane in every clean run):** check lap at 0.06: 143.9 s; 0.16 / 0.06: 77.3 / 81.9 / 78.9 s (Part I demo 73.7 / 75.3 / 77.1 s); 0.22 / 0.10: 58.1 / 62.3 / 60.7 s, no stop; **0.22 / 0.12: 50.7 / 53.0 / 55.6 s (mean 53.1 s, -30 % vs the Part I demo), no stop, 0 of 3809 frames without a lane**; 0.22 / 0.14: **fails** (not faster in lap 1, ~54 s of driving; robot lost in lap 2 with another robot on the track). **Classic at 0.22 / 0.12 fails twice at the first bend**: it takes the yellow line of another part of the track as its own left line and steers to the white side (no lane 3.7 % of frames outside the other-robot moments vs 0.0 % for the U-Net; both lines seen 19 % vs 37 %). Classic at 0.22 / 0.10 also fails (lap 1). **Lights off (ceiling lights off):** detection only on the straight: U-Net both lines 100 %, classic no lane 83 %; **U-Net 0.22 / 0.12: 3 laps 49.9 / 58.0 / 53.3 s, lane never lost**; classic even at 0.16 / 0.06 fails at the start (2 tries, lane lost after 3-9 s). **Speed at 0.22 / 0.12:** bend limit sqrt(a_lat × r) = 0.17 m/s in the sharpest bends (r ≈ 0.23 m); measured (odometry, median) 0.09 m/s in the sharp bends, 0.13 m/s in the wide bends, 0.15 m/s on the straights, mean 0.12 m/s. Classic Part I demo (0.16 / 0.06, 16 Nov bag): limit 0.12 m/s; measured 0.07 / 0.10 / 0.10 m/s, mean 0.085 m/s. At 0.14 the robot loses the lane in the bends. **Afternoon tests (U-Net):** 0.22 / 0.12 rerun 52.5 / 55.0 / 55.1 s, lane never lost (2 short stops of ~2 s), detection 25-27 ms/frame; 0.17 / 0.12: 51.7 / 54.0 / 54.9 s (same time, more room at the walls). Fail: a_lat 0.18 and 1.0, no lidar stop (hits the wall), opposite driving direction (the lane model expects yellow on the left). Smaller lidar stop zone 0.17 m / ±17°: not faster; 0.16 m / ±16° and 0.15 m / ±15°: fail → keep 0.20 m / ±20°. **Delay:** image taken → lane message 0.26 s (camera → PC 71 ms); with the follower and the speed-change limits about 0.5 s = 11 cm at 0.22 m/s against about 5 cm of lane margin: this, not the U-Net, limits the bend speed. Progress presentation: one driving direction is enough, ~53 s laps are fine. | Lab notes `~/autorace_notes/2026-11-30.md` (not in git), pictures `~/autorace_notes/dl_speed_20261130/` (camera at the stops, odometry maps); bags `20261130_090848_dl_3laps_016_alat006`, `20261130_095640_dl_3laps_022_alat010_claude`, `20261130_100319_dl_3laps_022_alat012_claude`, `20261130_101041_dl_3laps_022_alat014_claude`, `20261130_101554_classic_3laps_022_alat012_claude`, `20261130_102011_classic_1lap_022_alat012_claude`, `20261130_104035_classic_3laps_022_alat010_claude`, lights off `20261130_105635_dl_3laps_022_alat012_lightsoff`, `20261130_105950_classic_3laps_016_alat006_lightsoff`, afternoon `20261130_143612_dl_3laps_022_alat012_rerun`, `20261130_120233_dl_3laps_017_alat012`; pictures `~/autorace_notes/lights_off_20261130/` | ONNX Runtime; ROBOTIS TurtleBot3 Burger specification (max 0.22 m/s) |
| 4 Dec 2026 | P2.6c / P2.8 (lab): bend fixes on the robot, final setting | Lab PC, same setup as 30 Nov (U-Net run 2 512x192, ONNX Runtime, camera 640x480, `Saturation` 1.5, `ExposureValue` -1.0). New code from 1 Dec: `image_queue` 1 (default) and two bend fixes switched on live after the start: `offset_span 2` (/lane_detector) and `curvature_circle 0.08` (/lane_follower). Steps of `lab_part2/README.md` section 6, 3 laps each with a bag; clean = lane never lost, robot stays on the track. Then classic at the same settings. Delay from `bag_latency.py`. | **Delay:** camera → lane message median 121-138 ms with the U-Net (30 Nov 261 ms); detection 33-40 ms/frame (classic 6-15 ms). **U-Net 0.22 / 0.12, no fixes:** lap 1 54.2 s, then fails. **+ bend fixes (step 1):** **43.0 / 45.7 / 44.6 s clean**, confirmed 43.2 / 45.0 / 50.5 s (lap 3 slowed by a Wi-Fi drop). **+ `lookahead_gain 0.3` (step 2):** fails (zigzag). **U-Net 0.22 / 0.14 + fixes: 39.5 / 42.5 / 43.0 s clean, mean 0.151 m/s = final setting** (-45 % vs the Part I demo 73.7-77.1 s, -20 % vs 30 Nov; 30 Nov without the fixes 0.14 failed). a_lat 1.0 + fixes fails (bends too fast, leaves the course). **Classic + fixes: 0.22 / 0.12: 43.3 / 45.5 / 45.8 s clean** (30 Nov without the fixes: fails); **0.22 / 0.14: fails** (battery 11.3-11.4 V). So the fixes made both detectors faster; at 0.14 only the U-Net stays clean (and with the lights off only the U-Net works, 30 Nov). Problems: Wi-Fi drops (camera 9-25 Hz, delay up to 1.9 s) in 6 of 13 runs. | Lab notes `~/autorace_notes/2026-12-04.md` (not in git); bags `20261204_165358_step1e_dl_022_alat012_span2_circle008`, `20261204_170529_final_confirm_dl_022_alat012_span2_circle008`, `20261204_171748_step3_3laps_dl_022_alat014_span2_circle008`, `20261204_172408_classic_3laps_022_alat012_span2_circle008`, `20261204_172955_classic_3laps_022_alat014_span2_circle008` | – |
| 7 Dec 2026 | P2.8 (lab): final demo videos | Same code as 4 Dec; the bend fixes are now the code defaults (`offset_span` 2, `curvature_circle` 0.08). U-Net run 2 512x192 (ONNX Runtime), camera 640x480, `Saturation` 1.5, `ExposureValue` -1.0. One phone video + one screen recording (terminal and /lane/debug) per demo; no bag for the demo takes: every PC process that subscribes to the compressed camera gets its own copy over Wi-Fi (~2 MB/s each; 3 subscribers: camera 9.7 Hz, 0.5 s delay). Laps from the phone videos: time between the robot leaving its start point and being back on it (frame by frame, 20 fps, about ±0.1 s). | **Classic 0.22 / 0.12: 46.7 / 45.6 / 46.1 s**, one 0.2 s lidar blip (4 Dec: 43.3 / 45.5 / 45.8 s). **U-Net 0.22 / 0.12: 47.9 / 45.2 s + lap 3 until paused**, no stop, lane never lost (morning take with a bag: 45.4 / 45.8 / 46.2 s, clean). **U-Net lights off 0.22 / 0.12: 2 laps 46.8 / 46.0 s**. U-Net 0.22 / 0.14: 3-4 laps (best 43.9 / 43.2 / 43.6 s) but not stable: sometimes it lost the lane in a bend and failed, often in lap 3 (with a higher bend speed it fails early; classic already fails at 0.14), so the demos use 0.12. The GNOME screen recorder (~230 % CPU) slows the U-Net from 30-36 to 53-65 ms/frame. | Lab notes `~/autorace_notes/2026-12-07.md`, demo folders `final_demo_dl_20261207/`, `final_demo_classic_20261207/`, `final_demo_dl_lightsoff_20261207/` (phone videos and screen recordings, not in git); the bags of the day were not kept | – |
| 7 Dec 2026 | P2.9: latency, camera to output (asked by the professor) | From the 3 bags of 4 Dec (0.22 m/s, bend fixes, `image_queue` 1), per /lane message (its stamp = the image stamp): image stamp (robot) → image arrives at the PC (bag time) → /lane published → next /cmd_vel (follower timer 20 Hz). Medians while driving, 10-90 % in brackets. The camera → PC part also holds the robot/PC clock offset (not synced), and /cmd_vel → wheels (Wi-Fi back + OpenCR) is not in the bag. Tool: `autorace_notes/tools/bag_latency.py` | **U-Net 0.22 / 0.12:** camera → PC 77 ms (65-248), PC (queue + decode + warp + U-Net) 56 ms (42-73), follower 26 ms (5-45), **camera → motor command 168 ms (133-335)**; /lane 22.6 Hz (81 % of the 28 Hz images). **U-Net 0.22 / 0.14:** 86 / 57 / 25 ms, **total 177 ms (146-309)**. **Classic 0.22 / 0.12:** 87 / 16 / 26 ms, **total 137 ms (109-203)**; /lane 29 Hz (every image). Detection alone (node log): U-Net 33-40 ms/frame, classic 6-15 ms. The U-Net adds ~40 ms; Wi-Fi is the largest and most variable part (slow Wi-Fi on 7 Dec: camera → PC 243-460 ms; 30 Nov before the queue fix: camera → lane 261 ms). At 0.22 m/s, 170 ms = 3.7 cm driven before the command | – | 4 Dec bags `20261204_165358_step1e_dl_022_alat012_span2_circle008`, `20261204_171748_step3_3laps_dl_022_alat014_span2_circle008`, `20261204_172408_classic_3laps_022_alat012_span2_circle008` (autorace_notes, not in git) | – |
| 8 Dec 2026 | Simulation recheck with the final code (bend fixes `offset_span` 2, `curvature_circle` 0.08 as defaults) | `lane_bench.sh` (autorace_notes/tools), lanes-only track world, lab camera model: detection on 100 random poses (seed 1) + closed loop on B (11.8 m) and A, 8 runs: 0.12 / 0.04 with detection, then 0.16 / 0.06, 0.20 / 0.08, 0.22 / 0.10, 0.22 / 0.14, 0.22 / 0.20 (3 runs). Plus a screen recording of a run at 0.22 / 0.20 with the Gazebo window. | **Detection:** found 90.7 %, within 5 cm / 15° 66.7 % (28 Oct: 62 %), wrong lane 9.3 %, median 1.9 cm / 6.3° (2.5 cm / 7.2°): the centre-shift fix also helps in the sim. **B, all 0 line crossings:** 0.12 / 0.04 160.3 s (RMS 3.6 cm, clearance 6.3 cm); 0.16 / 0.06 138.1 s; 0.20 / 0.08 126.4 s; 0.22 / 0.10 113.2 s; 0.22 / 0.14 109.0 s; **0.22 / 0.20 99.3 / 98.3 / 104.4 s** (RMS 4.4 cm, clearance 4.7-5.5 cm) → same times as before the fixes (no false-bend slowdowns in the sim lines). The last 0.7-0.9 m of B (lines ending) take ~30 s at every setting (after 66 s of driving at 0.22 / 0.20 the robot is at 11.0-11.2 m of 11.84 m), which matches the recorded run (end region at ~66 s). | docs/report/figures/sim_path_012.png, sim_path_022.png; video `autorace_notes/sim_demo_20261208/` (not in git); results/lane_bench/final_* (not in git) | – |

### Stopping distance of the lidar hard stop (12 Nov 2026)

Distance the robot travels after an object enters the 0.20 m stop zone (±20° ahead): delays
(lidar scan age up to 0.2 s + Wi-Fi command delay ~0.3 s = 0.5 s) plus braking at the
controller's acceleration limit 0.4 m/s² (v² / (2 · 0.4)).

| Speed | During the delays (0.5 s) | Braking | Total | Margin left of the 20 cm |
|---|---|---|---|---|
| 0.12 m/s | 6 cm | 2 cm | **8 cm** | 12 cm |
| 0.16 m/s | 8 cm | 3 cm | **11 cm** | 9 cm |
| 0.20 m/s | 10 cm | 5 cm | **15 cm** | 5 cm (tight) |

Computed from the measured delays (not a separate drive test); consistent with the lab stops on
10 Nov (no contact at the wall panel or with the other robot). Not covered: a Wi-Fi spike (once
2.4 s on 9 Nov) and objects outside ±20°.

### Part II: region-of-interest crop of the DL input (23 Nov 2026)

The camera stays at 640x480; on the lab PC each frame is cropped before the DL model, so the model
processes fewer pixels. The same crop is applied to the training images and masks.
- Choice: the **bottom half of the frame, full width** (rows 240-479 of 640x480 = 640x240; rows
  300-599 of the 800x600 dataset images = 800x300), as fractions of the frame, so the same region in
  both (same 4:3 view).
- Why there: the Part I bird's-eye view reads only rows 282-479 (columns 77-603) of our camera image;
  in the dataset the topmost line pixel is at 53.7 % of the height or lower in 95 % of the images; the
  lines reach both image edges (so no side crop). Above the crop: walls, windows, ceiling, people.
- Effect on the labels (334 images): 0.06 % of the line pixels cut on average, 5.8 % at most (far line
  pieces). Line share of the pixels: white 1.4 → 2.8 %, yellow 1.9 → 3.8 % (less class imbalance).
- Checked: cropped pairs identical to the bottom half of the full pairs; contact sheets of all splits
  and 12 frames of the 16 Nov demo bag (`datasets/autorace_seg_crop/camera_check_640x480.jpg`).

### Part II baseline: Part I classic detector on the labelled images (23 Nov 2026)

The baseline the DL detector has to beat. The Part I code as it drove (`LaneDetector.masks()`,
parameters lane.yaml + real.yaml, our 800x600 calibration and mount) on all 334 labelled images:
image → bird's-eye view → classic white / yellow masks → mapped back to the camera pixels with the
same geometry (exact alignment with the labels), scored against the labels; label 255 left out.
Metrics summed over the images of a group: IoU = TP / (TP + FP + FN), Dice = 2 TP / (2 TP + FP + FN),
pixel accuracy, precision P / recall R. Two regions, both inside the DL input crop (bottom half):
**view** = the part the Part I bird's-eye view covers (42 % of the crop, what the lane logic uses),
**crop** = the whole crop (the classic detector does not look outside its view).

Test split (44 images), region view:

| Test images | white IoU | yellow IoU | mean IoU | mean Dice | pixel acc | white P / R | yellow P / R |
|---|---|---|---|---|---|---|---|
| all (44) | 0.538 | 0.752 | 0.645 | 0.779 | 0.976 | 0.62 / 0.80 | 0.87 / 0.85 |
| lights off (23) | 0.559 | 0.734 | 0.646 | 0.782 | 0.977 | 0.67 / 0.78 | 0.87 / 0.83 |
| lights on (21) | 0.517 | 0.771 | 0.644 | 0.776 | 0.975 | 0.58 / 0.82 | 0.87 / 0.87 |
| autorace track (20) | 0.448 | 0.738 | 0.593 | 0.734 | 0.971 | 0.50 / 0.80 | 0.84 / 0.86 |
| circle track (24) | 0.628 | 0.765 | 0.696 | 0.819 | 0.980 | 0.75 / 0.79 | 0.89 / 0.84 |

Test split, region crop: mean IoU 0.289 (white 0.200, yellow 0.377), mean Dice 0.441, pixel acc 0.951
(recall white 0.23, yellow 0.40: most line pixels of the crop lie outside the bird's-eye view).
All 334 images, view: mean IoU 0.628; lights off 0.616 (yellow 0.660), lights on 0.639 (yellow 0.741).
- Weak point: **white precision** (0.62 on test, 0.50 on the autorace track): wall feet, far wall
  edges and bright reflections pass the white contrast test. Second: pale / dark lines with lights
  off (yellow IoU 0.660 vs 0.741 over all images; worst folder bag_lights_off yellow 0.602).
- Pixel accuracy is 0.976 although white IoU is 0.54: with lines at a few % of the pixels it says
  little; IoU / Dice are the measures for the comparison.
- Limits: the dataset images were taken with the camera's default settings (Part I drove with
  Saturation 1.5 / ExposureValue -1.0) and by other robots (other mounts), so the filter sizes
  in metres are only approximate there.
- Code: package `autorace_dl` (`metrics.py`, `baseline_classic.py`; `ros2 run autorace_dl
  baseline_classic`). Files (not in git): `results/part2_baseline/` summary.md (all groups, both regions),
  per_image.csv, examples_test_lights_{off,on}_worst.jpg (image | label | classic).

### Part II: first U-Net training, run 1 (23 Nov 2026)

`autorace_dl` `train.py`: U-Net, ResNet-18 encoder (ImageNet weights), 14.33 M parameters, input 320x128
(the 800x300 crop resized), 229 training / 61 validation pairs. Weighted cross-entropy (weights from the
training pixel shares: background 1, white 5.8, yellow 5.0, label 255 ignored) + Dice loss; Adam
(encoder 1e-4, decoder 1e-3), cosine decay, batch 8, 100 epochs, augmentation (flip, rotation ±6°,
hue / saturation / brightness, contrast, noise, blur). Laptop CPU, 16 threads: 16 s per epoch, 27 min.

| Epoch | Train loss | Val loss | Val white IoU | Val yellow IoU | Val mean IoU | Val mean Dice |
|---|---|---|---|---|---|---|
| 1 | 1.548 | 1.478 | 0.500 | 0.624 | 0.562 | 0.717 |
| 10 | 0.317 | 0.527 | 0.640 | 0.659 | 0.650 | 0.788 |
| **22 (kept)** | 0.191 | 0.478 | **0.658** | **0.694** | **0.676** | **0.807** |
| 100 | 0.104 | 0.557 | 0.653 | 0.677 | 0.665 | 0.799 |

- Validation scored on the whole crop at the label size (800x300). Same images and region, Part I
  classic: mean IoU 0.261 (bird's-eye region only: 0.572). Test comparison: P2.3b.
- Learns in 10-15 epochs (pretrained encoder); after epoch 22 the training loss keeps falling but the
  validation loss rises slowly (0.48 → 0.56): mild overfitting, scores flat. 30-40 epochs are enough.
- Validation, best epoch: white P / R 0.81 / 0.78, yellow 0.79 / 0.86; lights off 0.693, lights on 0.663.
- What limits the score: 81 % of the wrong pixels lie within 2 px of a line edge (the lines are found,
  their borders differ). Colour check of the yellow errors: pixels only the model marks are yellow
  paint in 53 % of cases (label polygon too narrow), pixels only the label marks are yellow in 25 %
  (polygon past the line edge); agreed pixels 91 %, background 2 %. So a good part of the remaining
  error is label imprecision. Worst images include label errors (val lights_on_inverse 000015:
  yellow blob on the floor, white on the wall).
- Files (not in git): `results/part2_train/resnet18_run1/` (best.pt, history.csv, curves.png,
  val_worst.jpg: image | label | prediction | green agree, red model only, blue label only).

Why a ResNet-18 encoder (question from the progress presentation, 30 Nov):
- Measured against a deeper encoder (ResNet-34, same training, 1 Dec): no better on the test split, 1.4x
  slower; see "Part II: encoder comparison" below.
- Pretrained on ImageNet: with only 229 training images, a network trained from scratch would overfit;
  the pretrained encoder already knows edges and colours and learns our lines in 10-15 epochs.
- Smallest standard ResNet (about 11 M encoder parameters): the whole U-Net runs in 25-38 ms per frame
  on the lab PC CPU (ONNX Runtime), so real time without a GPU.
- Its stages give features at 1/2 to 1/32 of the input size; the U-Net skip connections join them, so
  thin lines keep their exact position while the deep layers still tell a wall from a white line.
- Good enough: test mean IoU 0.783 vs 0.645 classic, lane never lost on the robot; the speed limit is the
  controller, not the network (the queue delay and false bends found on 1 Dec are fixed in the
  node / controller, see "bend speed from the bags"). Two input sizes (320x128: 0.754, 512x192: 0.783)
  and two encoders were compared (ResNet-34: 0.768, 1.4x slower, 1 Dec); a smaller / faster encoder
  (MobileNet) was not tested.

### Part II: run 2 and the test comparison, U-Net vs Part I classic (23 Nov 2026)

Run 2: same as run 1 but input 512x192 and 40 epochs (38 s per epoch, 25 min). Best epoch 22:
val mean IoU 0.686 (white 0.668, yellow 0.705), Dice 0.814; bird's-eye region 0.634 (run 1: 0.617).
**Chosen on validation only: run 2 = main model**, run 1 kept as the faster variant; both scored once on
the test split (decision fixed before the test run). `autorace_dl` `evaluate_dl.py`: same 44 test images,
same labels, same regions and `metrics.py` as the P2.2 baseline (checked: on validation it reproduces
the training score 0.676 and the baseline 0.572).

Test split, mean IoU (Dice in brackets):

| Region | Images | Part I classic | U-Net run 2 (512x192) | U-Net run 1 (320x128) |
|---|---|---|---|---|
| bird's-eye view, all | 44 | 0.645 (0.779) | **0.783 (0.878)** | 0.754 (0.859) |
| bird's-eye view, lights off | 23 | 0.646 (0.782) | **0.739 (0.849)** | 0.718 (0.835) |
| bird's-eye view, lights on | 21 | 0.644 (0.776) | **0.837 (0.911)** | 0.798 (0.887) |
| whole crop, all | 44 | 0.289 (0.441) | **0.822 (0.902)** | 0.801 (0.890) |
| whole crop, lights off | 23 | 0.285 (0.437) | **0.802 (0.890)** | 0.783 (0.878) |
| whole crop, lights on | 21 | 0.293 (0.444) | **0.844 (0.916)** | 0.821 (0.902) |

Run 2, bird's-eye view, per class: white IoU 0.538 → 0.749 (precision 0.62 → 0.80, recall 0.80 → 0.92),
yellow 0.752 → 0.817 (P 0.87 → 0.85, R 0.85 → 0.95); pixel accuracy 0.976 → 0.985. Better in every
condition: largest gains autorace track white (IoU 0.448 → 0.642), inverse direction (+0.200), lights on
(+0.193); smallest on the ground circle (+0.029, the classic detector is already good there) and in the
bag scenes (+0.071). Whole crop: the U-Net finds the lines outside the bird's-eye view too (recall 0.93
vs 0.23 white).
- Lights off is still the harder case for the U-Net (0.739 vs 0.837 in the view region), but it gains
  there as well (+0.093).
- Test scores are higher than validation (0.822 vs 0.686 whole crop): the test labels were checked and
  corrected (23 Nov), the validation folders keep some wrong polygons and loose edges.
- Time per frame on the laptop (PyTorch CPU, 16 threads, crop + resize + network + upsampling):
  run 2 67 ms, run 1 42 ms; classic warp + masks 0.6 ms. Real time (camera 30 Hz) needs P2.4:
  ONNX / cv2.dnn and a cheaper output step (argmax at network size, warp only the bird's-eye cells).
- Files (not in git): `results/part2_eval/resnet18_run2_512/` and `resnet18_run1/` (summary.md with all
  conditions and both regions, per_image.csv, examples_lights_{off,on}.jpg: image | label | classic |
  U-Net).

## Part II: the U-Net in the ROS pipeline (P2.4, 24 Nov)

Method: the trained network is exported to ONNX (`autorace_dl/export_onnx.py`, opset 11) and run
without PyTorch: ONNX Runtime if installed, else OpenCV `cv2.dnn` (`segmenter.py`). Pipeline per
camera frame (640x480): bottom half (rows 240-479) → resize to the network input → class scores →
warped straight into the Part I bird's-eye view (one `cv2.remap` of the scores, bilinear, with the
bird's-eye map rescaled to the network grid) → best class per top-view cell → white / yellow masks
→ Part I line walker, lane centre and `/lane` (unchanged). Only the 160x140 top-view cells are
classified, not the 150 000 camera pixels. Node `lane_detector_dl` (package `autorace_dl`) =
the Part I node with these masks; `detector:=classic|dl` in the launch files, default classic. The
Part I code only got a hook for masks from outside (`LaneDetector.detect(top, masks)`).

Checks:
- ONNX vs PyTorch: largest score difference 3e-5 (OpenCV 4.10), 4.6 vs 4.5.4 (the lab PC version)
  1e-6, same class everywhere.
- Network time per frame on the laptop (i7-13700HX), 8 threads:

| Model | PyTorch (16 thr.) | cv2.dnn, OpenCV 4.6 | cv2.dnn, OpenCV 4.5.4 | ONNX Runtime 1.32 |
|---|---|---|---|---|
| run 2, 512x192 | 67 ms | 40 ms | 39 ms | **19 ms** |
| run 1, 320x128 | 42 ms | 20 ms | 17 ms | **8 ms** |

- ROS node on 60 s of the 16 Nov demo bag (compressed 640x480 at 29 Hz, 1728 frames), detection
  time logged by the node (decode not included):

| Detector | ms/frame | /lane messages | both lines | yellow only | white only | none | lane width (median) |
|---|---|---|---|---|---|---|---|
| classic | 6-8 | 1728 | 639 | 886 | 202 | 1 | 0.286 m |
| U-Net 512x192, cv2.dnn | 44-48 | 1261 (frames dropped) | 490 | 607 | 164 | 0 | 0.285 m |
| U-Net 512x192, ONNX Runtime | 25-28 | 1728 | 674 | 844 | 210 | 0 | 0.285 m |
| U-Net 320x128, ONNX Runtime | 13-16 | 1728 | 675 | 846 | 207 | 0 | 0.285 m |

- The U-Net masks in the top view give the same lane width as the colour masks (real 0.28 m), so the
  warp of the scores into the bird's-eye view is right. This demo bag is an easy one for the classic
  detector (the lane was never lost); the comparison in hard conditions is the robot itself
  (30 Nov, lights on and off) and P2.5 below.
- With ONNX Runtime both models keep up with the camera on the laptop; with `cv2.dnn` only the
  320x128 model does. The lab PC is measured on 30 Nov (P2.6).
- Files (not in git): `models/lane_unet_{512x192,320x128}.onnx` + `.json`.

## Part II: classic vs U-Net on the same frames, lights on and off (P2.5, 1 Dec)

Method: the two 30 Nov bags at the best setting (U-Net driving, 0.22 / 0.12), lights on
(`20261130_100319_dl_3laps_022_alat012_claude`) and ceiling lights off
(`20261130_105635_dl_3laps_022_alat012_lightsoff`). Every camera image goes offline through the
bird's-eye view and both detectors (each with its own previous-frame state, as in the node);
tool `autorace_notes/tools/bag_compare.py` (not in git). Caveat: the frames follow the path the
U-Net drove (on the robot, classic failed on these settings, see 30 Nov).

| Bag | Frames | Detector | Both lines | Yellow only | White only | No lane | Width (median) |
|---|---|---|---|---|---|---|---|
| lights on | 5448 | classic | 28.9 % | 49.7 % | 19.7 % | 1.6 % | 0.286 m |
| lights on | 5448 | **U-Net** | **38.1 %** | 40.8 % | 21.1 % | **0.0 %** | 0.286 m |
| lights off | 5380 | classic | 10.2 % | 54.0 % | 7.5 % | **28.3 %** | 0.285 m |
| lights off | 5380 | **U-Net** | **44.8 %** | 39.6 % | 15.7 % | **0.0 %** | 0.283 m |

- No frame where classic finds a lane and the U-Net does not; frames where only the U-Net does: 87
  (lights on), 1525 (lights off).
- With the lights off the U-Net sees both lines more often than with the lights on (44.8 vs 38.1 %);
  classic loses the lane in more than a quarter of the frames. This matches the robot runs: U-Net
  3 clean laps at 0.22 / 0.12 with the lights off, classic failed even at 0.16 / 0.06.

## Part II: bend speed from the bags (1 Dec)

Question: what limits the speed in the bends at the best setting (U-Net, 0.22 / 0.12, 30 Nov), and
what can be changed without the robot. Data: bag `20261130_100319_dl_3laps_022_alat012_claude`
(3 clean laps). Tools (not in git, `autorace_notes/tools/`): `bag_latency.py`, and a lap
simulator in the notes (lane-centre map built from the bag's detections and odometry, unicycle
robot with the measured delays, `control.py` unchanged).

1. Delay camera → lane message (bag stamps; recording PC clock):

| Stage | U-Net (30 Nov) | Classic (30 Nov, 16 Nov) |
|---|---|---|
| camera stamp → image on the PC (camera + Wi-Fi) | 66 ms | 60-67 ms |
| image on the PC → lane message (queue + processing) | **189 ms** | 12 ms |
| total | **256 ms** | 73-79 ms |

   The U-Net node needs ~42 ms per frame on the lab PC, the camera sends one every 33 ms; the
   subscription kept 5 images (ROS sensor-data default), so it was always full: 5 newer images
   were waiting at every lane message, each image waited ~150 ms. Fix: parameter `image_queue`
   (birdseye / lane_detector nodes), default 1 = always the newest image. Bag replay on the laptop
   with the speed of the lab PC (4 threads, 46-49 ms/frame): image → lane message 196 ms with
   queue 5 (lab: 189 ms), **63 ms with queue 1** (same lane statuses). Expected on the robot:
   camera → lane ~130 ms instead of 256 ms.
2. False sharp bends in the speed planner. The speed is v = min(v_max, sqrt(a_lat / κ_path)),
   κ_path = largest curvature of the path ahead (turn between path directions 10 cm apart).
   On the detected paths of the bag κ_path was 5.2 1/m (median) and 20.6 1/m (90 %), the track
   itself (map) 4.0 / 4.7 1/m: in 10 % of the frames the robot slowed to ≤ 0.076 m/s for bends
   that are not there. Cause: single-line paths (63 % of the frames) are the line shifted 14 cm
   sideways; the direction at each point came from its two neighbours, so a few mm of noise in
   the walked line turned it by several degrees and the 14 cm lever moved the point 1-3 cm, often
   backwards (a fold): 49 % of the single-line paths had κ_path > 10 1/m. Two fixes (parameters,
   off by default = Part I behaviour):
   - `offset_span: 2` (lane_detector): line direction from the points ±2 steps (±4 cm) away;
     single-line paths with κ_path > 10: 49 % → 16 %.
   - `curvature_circle: 0.08` (lane_follower): κ from the circle through the path points 8 cm
     before and after (exact on a true arc, a fold of a few mm hardly moves it).
   Both on the bag's paths: κ_path 4.9 / 6.2 1/m (50 / 90 %), speed limit of the slowest 10 % of
   the frames 0.076 → 0.139 m/s (track: 0.160).
3. Where the robot leaves the centre (map from the detections, lap 1-3): median 1.1-1.3 cm, at most
   5.8-8.2 cm to the left (yellow side) and 2.0-2.8 cm to the right. The large left deviations are
   at the exits of right bends (the track is 43 % right bends): the robot turns in late and runs
   wide. Robot response from the bag: odometry follows a turn-rate command after ~170 ms (incl.
   ~66 ms Wi-Fi back), the speed after ~0.3 s.
4. Lap simulator (relative only: it reproduces the lap time trend but runs wide less than the robot,
   ~3 cm vs 7 cm; perfect odometry). Line noise 1 mm so that its κ_path matches the bag:

| Setting | Lap | Runs wide (max) |
|---|---|---|
| 30 Nov: queue 5, Part I bend measure, a_lat 0.12 | 40.7 s | 3.0 cm |
| queue 1 | 40.0 s | 3.1 cm |
| queue 1 + both bend fixes, a_lat 0.12 | 36.7 s (-8 %) | 3.4 cm |
| queue 1 + both bend fixes, a_lat 0.10 | 39.7 s | 3.1 cm |
| queue 1 + both bend fixes, a_lat 0.14 | 34.6 s | 3.2 cm |
| queue 1 + both bend fixes, a_lat 0.12, `lookahead_gain` 0.3 | 37.0 s | **2.4 cm** |

   Conclusion: the bend speed was limited by the speed planner reacting to false bends (and the
   queue delay with the U-Net), not by the U-Net masks. With the fixes the same a_lat gives ~8 %
   faster laps; a shorter look-ahead at speed (`lookahead_gain` 0.6 → 0.3) runs wide ~30 % less,
   the margin needed to try a_lat 0.14 again. To be confirmed on the robot (7 Dec): only the
   robot shows the real wall margin.

## Part II: encoder comparison, ResNet-18 vs ResNet-34 (1 Dec)

Method: run 3 = the U-Net of run 2 with a ResNet-34 encoder (torchvision, ImageNet weights; same
channels per stage, 3-4-6-3 instead of 2-2-2-2 residual blocks), everything else identical: input
512x192, 40 epochs, same loss, optimiser, augmentation and seed. Best epoch chosen on validation,
then scored once on the test split with `evaluate_dl.py` (same regions and metrics as P2.3b), and
the ONNX file timed with ONNX Runtime (laptop i7-13700HX, 8 threads, CPU otherwise idle).

| | ResNet-18 (run 2, used) | ResNet-34 (run 3) |
|---|---|---|
| parameters (encoder) | 14.3 M (11.2 M) | 24.4 M (21.3 M) |
| compute per frame | 8.1 GMAC | 11.7 GMAC |
| training time per epoch (CPU) | 37 s | 50 s |
| best epoch / validation mean IoU (Dice) | 22 / 0.686 (0.814) | 20 / 0.691 (0.817) |
| **test, bird's-eye view, mean IoU** | **0.783** | 0.768 |
| test, lights off / on | **0.739** / **0.837** | 0.735 / 0.809 |
| test, whole crop, mean IoU (Dice) | **0.822** (0.902) | 0.812 (0.896) |
| ONNX Runtime per frame, 8 / 4 threads | **17.2** / 30.9 ms | 24.7 / 44.9 ms |

- The deeper encoder is not better: +0.005 on validation (61 images, within the run-to-run
  spread), -0.015 on the test split (view region), lower in both lighting conditions.
  With 229 training images the extra capacity does not help; both overfit after ~20 epochs.
- It costs 1.4x the time per frame. On the lab PC ResNet-18 already took ~42 ms per frame with lines
  in view (above the 33 ms between camera images); ResNet-34 would take ~60 ms (~17 lane messages/s).
- Choice: ResNet-18: same or better accuracy, 40 % less compute, the only one of the two that is close
  to real time on the lab PC CPU. Not driven on the robot.
- Files (not in git): `results/part2_train/resnet34_run3_512/`, `results/part2_eval/resnet34_run3_512/`,
  `models/lane_unet_r34_512x192.onnx`.

