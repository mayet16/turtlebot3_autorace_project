# Task list and plan

Project development runs from 26 Oct to 7 Dec 2026, with lab days on Mondays. The defense is
**Mon 14 Dec 2026**. Each task becomes one GitHub issue on the Project board and one git branch
`task/Txx-short-name`, merged into `master` when it is done (see README → Git workflow).

Status: ☐ to do · ◐ in progress · ☑ done

## Phase 0 – Setup (23–25 Oct)
| ID | Task | Done when | Status |
|---|---|---|---|
| T00 | Folder structure, docs, local git repo | first commit on `master` | ☑ |
| T01 | Private GitHub repo + Project board (Kanban) + one issue per task | `git push` works, board shows T02–T16 | ☐ |
| T02 | Questions for the professors: missions required? arena layout? (Part II = deep learning and the partner are settled) | answers written in `docs/REQUIREMENTS.md` | ◐ |

## Phase 1 – Part I in simulation (laptop, Jazzy + Harmonic)
| ID | Task | Done when | Status |
|---|---|---|---|
| T03 | `autorace_sim`: AutoRace 2020 track for Harmonic (reuse the Module 5 port script), launch file with the camera robot | robot spawns on the track and the camera image shows the lanes | ☑ |
| T04 | Camera model + bird's-eye view (IPM), with separate configs for sim and real | straight top-down lanes in the debug image (sim done; real profile finished in T10) | ☑ |
| T05 | `autorace_lane`: classic yellow/white detector (HSV + line search), outputs the lane centre and heading error, plus debug images | lanes found along the whole track, logged as a rosbag (done: ground-truth benchmark instead of a bag; baseline in REPORT_NOTES) | ☑ |
| T06 | Controller (PD or pure pursuit), speed lower in curves; `cmd_vel` as Twist or TwistStamped by parameter | full lap without leaving the lane (done for all normal lane sections: 11.5 m with 0 line crossings; the oval intersection needs T08) | ☑ |
| T07 | Metrics tool: lap time, cross-track error, off-lane events | one table per run in `docs/REPORT_NOTES.md` (sim part done in T06: `lane_monitor`; real-robot timing left) | ◐ |
| T08 | AutoRace missions in sim (decided 24 Oct: we implement all six; split into T08.0–T08.8 below) | full lap with all missions passes in sim | ☑ |

## T08 – Missions (sim first, one branch per subtask)
**Work order (decided 26 Oct):** finish all six missions in sim, one at a time, each switchable
by the `missions` parameter (the course slides only ask for lane tracking; the professor's answer
on the missions is still open). Then optimise the lane following. Part II (deep learning)
starts after the dataset labelling, in about a week.

**Rule: no learning in Part I** (decided 25 Oct): only hand-written algorithms. Training (ML/DL) is for Part II. A mission part that cannot be done well without learning is skipped.
Lap order from the start line: traffic light → intersection → construction → parking → level
crossing → tunnel → back to the start. Map of the signs and objects:
`docs/figures/T08_mission_map.png`. Each mission can be switched off by a parameter, so a
mission that the arena does not have (answer to T02) costs nothing on the real robot.

| ID | Mission | What the robot must do | Method (plan) | Done when (measured in sim) | Status |
|---|---|---|---|---|---|
| T08.0 | Mission world | – | Gazebo Harmonic has no ROBOTIS plugins, so a `mission_world` node in `autorace_sim` does their job with gz services: traffic light red 5 s → yellow 1 s → green 5 s (same cycle as the ROBOTIS plugin), level-crossing bar down/up every 10 s (same poses), intersection arrow left or right (`arrow:=left\|right\|random`), a parked robot in one parking slot (`parking:=left\|right\|random`). `lane_monitor` gets mission zones from the ground truth: time per zone, red-light violations, contacts with the bar, barriers or tunnel walls, which slot the robot parked in. | `missions:=all` world shows all mission objects working; referee events logged (done: light, bar, arrow, parked robot verified in camera images; red-light violation and bar contact caught on the plain lane follower) | ☑ |
| T08.1 | Mission framework | – | New package `autorace_missions`: `mission_manager` state machine (LANE → mission → LANE), a sign detector without learning (colour candidates + hand-written shape/colour/symbol rules; SIFT as in ROBOTIS for comparison; the real signs are checked in T10), and a command interface to the lane follower: speed limit, stop, preferred line (left/right) and a pass-through for mission `cmd_vel` (lidar manoeuvres). | 9 sign types recognised in teleport tests (precision/recall table); state changes logged (done: rules recall 0.93 at 0.4–0.7 m, precision 0.95, SIFT 0.20; missions start at their signs in closed loop) | ☑ |
| T08.2 | Traffic light | wait at red and yellow, go at green | red/yellow/green colour masks + round blobs in the region right of the road; the light must be seen in N frames before it counts | 10 starts at random light phases: 0 red-light violations (done: 20 starts, 0 violations; rules: lamp in a dark housing, pass only at the start of a green phase) | ☑ |
| T08.3 | Intersection | read the arrow, take that branch | intersection sign → slow down; left/right arrow (sign detector) → follow the yellow line (left) or the white line (right) through the junction; no-entry sign | 10 runs per direction: correct branch 100 % (done: 20/20 from starts before the sign + 6/6 full runs from the start line with the traffic light, 0 line crossings, 0 contacts; tight bends taken on a circle around the fitted bend centre) | ☑ |
| T08.4 | Construction | pass the 3 barriers without touching them | construction sign → lidar: steer around each barrier (gap following), then rejoin the lane | 10 runs: 0 contacts, back in lane after the zone (done: 10/10 from varied starts before the zone, 0 contacts, 0 line crossings, all back in lane; min barrier clearance 1.2 cm, median 1.7 cm; lidar barrier map + pursuit of a path through the gaps) | ☑ |
| T08.5 | Parking | park in the free slot, leave again | parking sign → follow the left arrow into the parking area; lidar finds the occupied slot; drive into the free one, stop inside the lines for 3 s, reverse/turn out, rejoin the lane | 10 runs, random occupied slot: parked inside the lines, 0 contacts (done: 10/10 fully inside the free slot, occupied slot alternating, varied starts; 0 contacts, min clearance to the parked robot 2.9 cm; all back on the road; the only line crossings are the dashed slot line, in and out) | ☑ |
| T08.6 | Level crossing | stop while the bar is down | stop sign → slow; red/white bar by colour (stripes) and lidar; stop ≥ 10 cm before it, go when it is up | 10 runs at random bar phases: 0 contacts (done: 10/10 at bar phases 0..18 s of the 20 s cycle, 0 contacts, 0 line crossings, front ≥ 20.5 cm before the down bar, waits 1–19 s; camera only: the lidar beam is above the bar) | ☑ |
| T08.7 | Tunnel | drive through the dark tunnel without lines | tunnel sign → no lane: lidar navigation from the entrance to the exit around the obstacle (reactive gap following towards the known exit direction; Nav2 with a map as ROBOTIS does is the fallback) | 10 runs: exit reached, 0 contacts (done: 10/10 exit reached, 0 contacts, min clearance 2.1 cm to a wall and 10.1 cm to an obstacle, 36–39 s in the tunnel; occupancy grid + A* + pure pursuit instead of reactive gap following, which got stuck) | ☑ |
| T08.8 | Full lap | everything in one run | all missions on, random arrow, parking slot and light/bar phases | N laps: success rate per mission, lap time, video; table in REPORT_NOTES — done 28 Oct: 5/6 laps fully correct, 343–355 s (no video yet; 1 open: swing at the left-branch end) | ☑ |

## Phase 2 – Lab computer (Humble + Gazebo Classic)
| ID | Task | Done when | Status |
|---|---|---|---|
| T09 | Build on Humble, run on the official `turtlebot3_autorace` world, fix the API, topic and `cmd_vel` differences | the same lap works on the lab PC | ☐ |

## Phase 3 – Real robot in the arena (Part I)
| ID | Task | Done when | Status |
|---|---|---|---|
| T10 | Real bringup: Pi camera compressed stream → lab PC, calibration (intrinsics exist from Module 5), measure the IPM points on the arena (prepared 28 Oct: `tools/mount_check.py`, `tools/record_bag.sh`, clock guard, guide `docs/lab_notes/REAL_ROBOT_GUIDE.md`) | correct bird's-eye view of the arena (done 2 Nov: lane width 0.28 m, z 0.106 m, pitch -0.070 rad, width on the straight 28.6-28.8 cm; `docs/lab_notes/2026-11-02.md`) | ☑ |
| T11 | Tune the colour thresholds and the controller on the arena; record videos and rosbags | 3 clean laps in a row, on video (2 Nov: 2 laps at v_max 0.12, lap 92.7 s, slight contact with the yellow line before the tunnel; camera delay ~0.5 s handled in the follower) | ◐ |

## Phase 4 – Part II: robust lane detector
| ID | Task | Done when | Status |
|---|---|---|---|
| T12 | Dataset: the professor's AutoRace dataset (~340 real images, fixed train/val/test split, labelled by the whole class with X-AnyLabeling + SAM 2.1: polygons `white_line`, `yellow_line`, maybe `track`; ours: Mayet 22 train images, Haroon 25 validation images, see `docs/DATASET.md`), plus our sim and arena images | our share labelled; all class labels collected and converted to masks in `datasets/` (not in git) | ☐ |
| T13 | `autorace_lane_ml`: deep learning lane detector (e.g. a light segmentation CNN with lighting/colour augmentation), inference on the remote PC | better than T05 on the perturbed test set | ☐ |
| T14 | Robustness benchmark: sim lighting/colour perturbations + real runs + the professor's test split (per condition: lights on/off, circle/track, inverse), classic vs ML | comparison table and plots in the report notes | ☐ |
| T15 | Speed tuning for the bonus: maximum speed without leaving the lane | best lap time, measured on the real robot (sim done 28 Oct: lane following v_max 0.22, a_lat 0.20, 0 crossings, B 41 % faster; full laps 5/6 with the near-object limit, −11 % lap time; real robot left) | ◐ |

## Phase 5 – Deliverables
| ID | Task | Done when | Status |
|---|---|---|---|
| T16 | Documentation (README, architecture, usage per platform, sources/acknowledgements), media, slides, demo rehearsal, tag `v1.0` | everything pushed by 7 Dec | ☐ |

## Weekly plan
| Week | Dates | Laptop (Jazzy sim) | Lab Monday |
|---|---|---|---|
| 0 | 23–25 Oct | T00, T01, T02 | – |
| 1 | 26 Oct – 1 Nov | T03–T06 (done early), T08.0, T08.1, T08.2 | ask T02; record raw real-camera bags of the arena (for T10/T12) |
| 2 | 2–8 Nov | T07, T08.3–T08.6 → **Part I works in sim** | T09 quick check on Humble |
| 3 | 9–15 Nov | T08.7, T08.8 → **all missions in sim** | T10, T11 → **Part I on the real robot**; project review |
| 4 | 16–22 Nov | T12, T13 | record more real data under different lighting |
| 5 | 23–29 Nov | T13, T14 | T13 on the real robot; project review |
| 6 | 30 Nov – 6 Dec | T14, T15, T16 | T15 speed runs, record the demo videos |
| 7 | 7 Dec | feature freeze, `v1.0` | last lab day: full rehearsal |
| – | **14 Dec** | **Defense** | |

Note: a short Humble + real-robot check every Monday (from week 1) is much safer than leaving it
all to the end, because real-camera problems take the longest to fix.
