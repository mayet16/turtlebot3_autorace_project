# autorace_missions (T08)

The AutoRace missions: sign detection, the mission manager, and (from T08.2 on) the mission
behaviours. **Every mission can be switched off**, because the real arena does not have all
of them.

```bash
ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect          # tab 1 (sim)
ros2 launch autorace_missions missions.launch.py                              # tab 2
ros2 launch autorace_missions missions.launch.py missions:=parking,tunnel     # some only
ros2 launch autorace_missions missions.launch.py profile:=real                # lab robot
ros2 topic echo /mission/state
ros2 run rqt_image_view rqt_image_view /signs/debug
```
`missions.launch.py` starts the lane following (`autorace_lane`), the sign detector and the
mission manager. `missions:=` overrides the list of the config file; in sim it must match the
world (`autorace_sim … missions:=`).

## Mission switch
| Value | Meaning |
|---|---|
| `all` | traffic_light, intersection, construction, parking, level_crossing, tunnel |
| `none` | lane following only |
| `parking,tunnel` | only these (any comma list) |

Set it once for the arena in `config/missions_real.yaml` (`missions: none` until we know which
missions the arena has). A mission that is off never starts: its signs are ignored.

## Nodes
| Node | In | Out |
|---|---|---|
| `sign_detector` | camera image (+ camera_info or calibration file) | `signs` (`SignArray`: name, score, box, distance, bearing; the level crossing bar as `bar_down` / `bar_up`), `traffic_light` (`TrafficLight`: colour, box, distance), `signs/debug` |
| `mission_manager` | `signs`, `lane`, `scan`, TF | `control/command` (`DriveCommand`), `control/mission_cmd` (Twist), `mission/state` |
| `lane_follower` (autorace_lane) | `control/command`, `control/mission_cmd` | `cmd_vel` |

**Lane follower commands** (`autorace_interfaces/DriveCommand`):
- `FOLLOW` with a speed limit.
- `STOP`.
- `EXTERNAL`: the mission drives itself through `control/mission_cmd`. The lidar still stops the robot at 0.10 m.

If no command arrives for 1 s, the follower goes back to plain lane following. So the lane
following works the same without the manager.

**Mission manager** (`manager.py`, no ROS, unit-tested):
- States: LANE → one mission → LANE.
- A mission's sign must be seen closer than 0.6 m in 3 frames within 1 s before the mission
  starts.
- After a mission ends, it can't start again for 20 s. The traffic light and the level crossing
  run once per lap: their objects are seen again after passing.
- **Lap order** (`lap_order`, on by default): after a mission, only the next one or two enabled
  missions may start, so one can be missed. Before the first mission, any can start. A wrong
  sign elsewhere on the track can't start an unrelated mission. In a full lap a misread sign
  once started the tunnel mission after the intersection.
- **A mission that gives up does not count:** light lost, no bar seen, no tunnel entrance, or
  no arrow read means a wrong trigger. It doesn't move the lap order on. Otherwise a false
  traffic light before the tunnel ruled the tunnel out.
- **Next mission takes over:** a mission whose essential part is done (`preemptible()`: the
  intersection after its first turn, once its next bend is seen or after a second turn) ends
  when the next mission's trigger is met. The left branch of the intersection ends at the
  construction zone, and the intersection mission followed the inner line into barrier 1.
  Before its next bend is seen, the lidar sees the barriers across the island from the
  straight part of the left branch; taking over there left the robot crawling along the
  wrong road (2 laps).

| Mission | Started by |
|---|---|
| traffic_light | any light colour closer than 1.0 m (2 frames in 0.6 s) – T08.2 |
| intersection | `intersection` sign closer than 0.8 m and on the right (it stands level with the fork; from the traffic light it is seen about 1 m away, to the left), then the `left` / `right` arrow – T08.3 |
| construction | `construction` sign, or the lidar: two parallel barrier faces ahead, the nearest closer than 0.6 m – T08.4 |
| parking | `parking` sign – T08.5 |
| level_crossing | `stop` sign, or the bar seen down closer than 0.8 m – T08.6 |
| tunnel | `tunnel` sign, or the lidar: an opening ahead (walls on both sides closer than 0.7 m, 0.25–0.45 m apart). Coming out of the U-turn the sign is seen only at bad angles – T08.7 |

## Sign detection (`signs.py`, `sign_rules.py`)
**Part I uses no trained model**, only hand-written algorithms. Learning is for Part II. A
learned classifier that was tried is kept in `src/autorace_lane_ml/sign_svm` for Part II.

1. **Candidates:**
   - Saturated red, blue or yellow pixels, in the image part where signs can be (the top 55 % for a level camera).
   - The pixels are joined by a small closing; each outer contour is one candidate.
   - Kept only if the size and aspect are plausible (up to 2.6 : 1, for signs seen from the side).
   - Boxes cut by the image border are dropped.
2. **Classification by rules**, method `rules` (default). Everything is measured inside the plate: the convex hull of the plate colour, after removing the thin strip of the sign box's side face.

   | Colour group | Rule | Sign |
   |---|---|---|
   | blue | fills its box (square, fill ≥ 0.9) | parking |
   | blue | circle; the white arrow's stem is in the lower half on the right | left |
   | blue | circle; the stem is on the left | right |
   | red | a continuous white bar across the middle | noentry |
   | red | other white inside (letters) | stop |
   | red | no white inside (e.g. a lamp) | rejected |
   | yellow + red | triangle (fill 0.35–0.75); the darkness pattern of the symbol is compared with the 3 triangle templates | construction / intersection / tunnel |

   - A plate is never much wider than tall.
   - Triangles seen more than about 55° from the side are not read.
   - The thresholds were set by hand from measurements on the templates and the sim tuning images.
   - Also available for comparison: `template` (masked colour correlation with every template) and `sift` (the ROBOTIS method).
3. **Distance:** `fy × plate height / box height`. **Bearing:** from the box centre.

```bash
# 1. labelled sim images (robot teleported in front of every sign + random places)
ros2 launch autorace_sim autorace_sim.launch.py camera:=pi_cam_rect gui:=false arrow:=right
ros2 run autorace_missions sign_dataset --ros-args -p output:=~/autorace_ws/results/signs/tune_right
# 2. score a method (thresholds were tuned on tune_right, scored on the test sets)
ros2 run autorace_missions sign_eval ~/autorace_ws/results/signs/test_left --method rules
```
Ground truth (`sign_truth.py`):
- **Scored:** a sign whose plate centre is inside the image, within 1 m, seen within 60° of its face.
- **Don't care:** signs up to 3 m away, or seen up to 85° from the side. Finding them is fine; missing them is not counted.
- **Not modelled:** occlusion.

**Real arena (T10):**
- Check the rule thresholds on arena images.
- Put photos of the arena signs in `templates/real/`: `<sign>.png`, an optional `<sign>.mask.png`, and `templates.yaml` with the plate sizes in metres. Only the triangle symbols and the `template` method use these photos.
- Set `templates: real`.

## Traffic light (T08.2, `traffic_light.py`, `behaviours.py`)
Rules, no learning. The ROBOTIS light is a black housing (0.12 × 0.25 m) with three lamps;
only the lit lamp is coloured (an ellipse 0.093 × 0.062 m).

**Detection.** A lamp is accepted when:
- it is a blob of saturated red, yellow or green, filled like an ellipse, 0.5–2.6 times as wide as tall;
- it has no white inside (a STOP plate has white letters);
- the strip directly above or below it is dark (the housing);
- beside the housing it is not dark (the background). This rejects a yellow lane dash on the black floor.

The flanks are also checked at the height of the housing, because the bottom lamp can have the
floor behind it. The nearest lamp wins. Distance = `fy × lamp height / box height`.

**Mission:** the robot passes **only at the start of a green phase**. The light stands 0.2 m
beside the road, so the camera loses it in the last ~0.2 m before the stop line, and the robot
needs about 2 s for that part. So green is trusted only when the robot saw it turn green:
1. **Approach:** when any light is confirmed (2 frames within 1 m), creep at 0.05 m/s until the light is 0.32 m away.
2. **Wait:** stand still until red or yellow turns into green. A robot that arrives during a green it didn't see start waits for the next one.
3. **Go:** normal lane following, if green started less than 1 s ago **and the robot was already at the waiting place when it started**. Green lasts ~5 s and the pass from the waiting place takes ~4.3 s (at the curve speed limit), so a robot even a few cm back waits for the next green (one lap crossed on red this way). The mission ends when the light is out of view.

**Safety:** the robot also goes if the light has been lost for 3 s, or after 60 s at most.

## Intersection (T08.3, `behaviours.py`)
Rules and geometry, no learning. The AutoRace 2020 fork, measured on the track texture:
- The road turns left into a junction.
- **Left branch:** a 180° left turn around the tip of the yellow line (a U of 0.12 m radius), around the island, then a 90° left turn into the next road.
- **Right branch:** a 90° right turn around a corner of the white line, around the island, then a 180° right turn around a bend of the white line.

In each branch, one line runs from the fork through the merge into the next road: the yellow
line on the left branch, the white line on the right one. So **following only that line keeps
the branch**. The lane follower got a one-line mode for this (`DriveCommand.line`, see
autorace_lane). In the tight bends that line is on the inside of the turn, and the level
camera cannot see it (it sees the floor from about 0.2 m ahead). Steps:
1. **Read the arrow:** slow down to 0.08 m/s. Count the `left` / `right` detections closer than 1.2 m. An arrow is read after 3 detections, if it has more than the other arrow. The choice is then locked. Meanwhile the yellow tip (step 3) is already being fitted: it leaves the camera view soon after the sign is close. In a full lap the arrow sign is out of view from the end of the curve before the fork until the fork itself, so it is often read only there. If the tip centre is abeam (the left turn would start) and no arrow is read yet, the robot stops and waits for it. For the same reason this mission starts at 0.8 m from its sign, not 0.6 m. Not 1.0 m: the sign is 0.99 m from the traffic-light stop line, and the slow intersection mission started there made the robot cross the line on red.
2. **Follow the branch line:** yellow for left, white for right. For left, follow the white line until the first turn: it is the outer line of the road's left turn into the junction and always in view. Following the yellow tip instead pulls the robot across it.
3. **Find the bend:** look for a tight bend on the inside of the branch line (it turns ≥ 1.2 rad within 0.3 m). Fit a circle to the curved points of that part of the line. Its centre is the centre of the turn, kept in odometry as the median of the fits. Filters:
   - Only fits on the inside count, and only from closer than 0.55 m.
   - Only a line that starts less than 0.40 m ahead of the robot counts, i.e. the robot's own lane line, and only a centre at least 20° to the inside. The island also ends in a yellow U, but as a separate line further ahead, nearly straight ahead (centre at about 13°; the tip's at 35–55°).
   - A fit more than 0.1 m from the current centre is ignored, unless it was made from nearer: then it replaces the older fits. Far fits can be about 0.12 m off; near ones are within about 2 cm.
4. **Turn:** when the centre is nearly abeam (1.2 rad to the side) or closer than 0.26 m, drive on the circle of radius 0.23 m around it, with feedback on the distance to the centre and on the heading. The turn ends when the line is seen again on its side and nearly parallel (within 0.5 rad), after at least 1 rad of turning.
5. **End:** 0.3 m after the second turn (4 m after the arrow at most), then normal lane following.

**Fallback:** if the line is lost for 0.4 s outside a turn and the bend's centre is known, the
robot goes straight on until the centre is abeam, then turns around it (the line often bends
out of view before that). Otherwise
drive an arc of radius 0.23 m towards the arrow side until the line is seen again. Exception: on the left branch, before the
first turn, the white line is lost at the fork itself. The turn around the tip then starts if its
centre is known; a blind arc there would cross the tip. A completed arc counts as a turn (e.g.
the right branch's corner at the fork is often taken this way). Otherwise the mission would go on following one line into the next road, where
that line can be on the inside of a corner.

The no-entry sign next to the arrow is not used: the robot's route never needs it.

## Construction (T08.4, `construction.py`, `behaviours.py`)
Lidar and geometry, no learning. The zone is a double-wide road (0.49 m between the lines)
with three barriers (boxes 0.25 × 0.10 m across the road), each closing one half of it,
alternately right / left / right of the robot's path. The gaps are 0.23–0.26 m wide and
the burger is 0.178 m wide, so about 2.5–4 cm are left on each side. The road turns left right after the
last barrier.
1. **Trigger:** the construction sign, or the lidar: at least two straight faces of barrier
   length ahead within 1.2 m that are parallel, the nearest within 0.6 m.
2. **Barrier faces:** each scan is split into runs where neighbouring points are more than
   6 cm apart. A run 0.12–0.32 m long and straight (PCA, RMS ≤ 3 cm) is a barrier face. Faces are
   kept in a map in odometry and merged when their centres are within 0.12 m, because the
   third barrier is hidden behind the first one at the start. Later faces must lie in a
   0.45 m corridor around the road and be square to it (this rejects the walls and lines along the road).
3. **Road and sides:** the road direction is the mean normal of the faces, oriented from the
   start towards the barriers (not the robot's heading: it may still be turning into the
   zone). A barrier closes the half of the road that its centre is in. The middle of the road is the
   mean lateral position of the barriers.
4. **Approach:** follow the lane at 0.05 m/s until the robot is within 0.3 rad of the road
   direction and the nearest face is closer than 0.6 m. The map is then started again: faces seen
   from far away or at a steep angle were skewed.
5. **Path:** for each barrier, two waypoints on the gap's centre line (0.13 m beside the
   barrier's free end), 0.13 m before its face and 0.12 m behind its back. The robot follows this
   polyline by pursuit: it steers to the point 8 cm further along the path than its nearest
   point on it, so it lines up on each gap before the barrier. It turns on the spot when the
   heading error is larger than 0.4 rad. The map and path are updated with every scan.
6. **End:** at the front face of the last barrier; normal lane following then takes the road's
   left turn while it is still in view (ending later left the robot facing the outer wall
   with no line in view). After 90 s the mission also ends.

## Parking (T08.5, `behaviours.py`)
Camera, lidar and odometry, no learning. Measured on the track texture:
- From the road, a 0.254 m wide aisle goes off to the left. The road's yellow line turns into it around a corner of about 0.1 m radius.
- At the end of the aisle there are two slots, one on each side of it: 0.24 m wide and 0.5 m long, along the aisle.
- A TurtleBot is parked in one of them. In the simulator its slot is chosen at launch: `parking:=left|right|random`.

The aisle has a yellow line on **both** sides. The lane detector reports only one of them, and the one-line follower can follow the wrong one, so the aisle is driven by geometry and by the side of the line seen.

Steps:
1. **Enter:** the parking sign (< 0.6 m) starts the mission. Follow the lane at 0.08 m/s. The road direction is the mean heading meanwhile. Fit a circle to the yellow corner into the aisle (the same code as the intersection bends, class `BendTurns`). When its centre is abeam, drive around it until the robot has turned 90° from the road.
2. **Aisle:** follow the aisle centre line by pursuit. The line is at 90° to the road and `turn_radius` from the corner centre.
   - The fitted corner can be up to 7 cm off along the road, i.e. across the aisle, and the road direction a few degrees off. So both the centre line's position and its direction are corrected from the aisle line in view: its side tells which line it is, the centre is 0.127 m beside it, and its angle in the image is the heading error.
   - The lidar looks for the parked robot: a small cluster (≤ 0.2 m) of scan points 0.10–0.45 m to the side. Only its lidar is at our beam's height (about 5 cm tall), and while driving the robot pitches a little, so it is often seen only when close.
   - Once it is seen, the robot drives 3 cm off the centre, away from it. Turning on the spot, the rear corners swing out to 0.135 m from the wheel axle.
   - The robot stops when the parked robot is abeam, or 0.77 m along the aisle from the entry corner (level with the slots). If it was not seen yet, the robot stands still for up to 2 s and looks again: standing still, the lidar sees it reliably. With no parked robot, it takes the left slot.
3. **Into the slot:** the free slot is the other one. Turn on the spot by 90° (0.6 rad/s; faster turns slip more). Drive until the body centre is 0.246 m beside the aisle centre line, slowing down at the end so the robot stops on the spot. The lidar centre of the parked robot is a few cm off, so it only gives the side.
4. **Park:** stand still for 3 s.
5. **Out:** reverse the same distance, then turn on the spot to face back down the aisle.
6. **Exit:** drive down the aisle steered by the aisle line in view: keep it parallel, aim for the centre beside it. The odometry heading is a few degrees off after two turns on the spot (wheel slip: in the simulator up to 0.2 rad).
   - Fit the corner where the aisle's other line turns left onto the road. Without a fit, the corner is expected 0.45 m across the aisle from the entry corner.
   - Drive around the corner until the robot faces along the road again, then normal lane following.

The simulated referee reports a stop in the parking zone after 2 s with less than 2 cm and 0.05 rad of motion (the simulated burger creeps ~0.5 cm/s after a stop), and whether the robot was then fully inside a slot and in the free one.

## Level crossing (T08.6, `level_crossing.py`, `behaviours.py`)
Camera only, rules, no learning.
- **The bar:** a 0.30 × 0.02 × 0.05 m box with red and white stripes. Down, it lies across the road 0.125 m above the floor; up, it stands beside the road. In the simulator it goes down and up every 10 s.
- **Why not the lidar:** its beam is at 0.172 m, above the bar.
- **Detection** (in the sign detector node, published as signs `bar_down` / `bar_up`): at least 2 red, rectangle-like blobs of similar size, lined up with short gaps. Side by side means down, one above the other means up. The box around them must be ≥ 2 × longer than thick (the raised pole seen from the waiting place: two square-looking stripes and the white one between, 2.4).
  - A STOP plate, a no-entry plate or a red lamp is a single red blob, so it is never taken for a bar.
  - Distance = fy · 0.05 m / bar height (down), or fy · 0.30 m / pole length (up). When part of the pole may be out of the image, the distance is unknown and the pole counts as near.
  - Measured in the simulator: found down from 0.65 m to 0.2 m, and up. The distances come out 2–4 cm short, which is on the safe side.
- **Mission** (stop sign < 0.6 m, or a down bar < 0.8 m and within 0.35 rad of straight ahead, starts it; the bar lies across the robot's own road, and from the road after the parking the bar on the road below is seen ~0.6 rad to the left). The robot needs about 5 s from its waiting place to be clear of the bar, so, as with the traffic light, it passes only when it saw the bar go up:
  1. **Approach:** follow the lane at 0.06 m/s. Every sighting of the bar down within 1 m (and 0.35 rad) gives its position in odometry (camera + distance along the bearing).
     - The robot stops at the waiting place, 0.20 m from the camera to the bar, even when the bar is no longer detected. The front is then about 0.2 m before the bar; at least 10 cm is required.
     - It also stops when the bar is seen up with the pole closer than 0.5 m: it doesn't know how much up time is left, so it waits for a whole cycle.
     - In full laps the down bar sometimes was not detected in the last images before the robot reached it, and the robot drove on into it. Hence the remembered position.
  2. **Wait:** stand still until the bar, after being seen down, is seen up (the raised pole). It also counts as up after 3 s without seeing it down while waiting.
     - It must have been seen down from closer than 0.45 m. From further away, the rest of the up phase is too short to pass, so the robot waits for the next cycle.
  3. **Pass:** follow the lane at ≥ 0.12 m/s; done 0.45 m after the bar was last seen.

  Safety: the robot passes anyway after 40 s of waiting; the mission ends if no bar is seen within 1.8 m.

## Tunnel (T08.7, `tunnel.py`, `behaviours.py`)
Lidar and odometry, no learning.
- **The tunnel:** a room of about 2 × 2 m with 0.25 m high walls, which the lidar sees. There are no lines inside, and three round obstacles (r = 0.1 m) stand at positions the robot is not told.
- **Openings:** the robot enters through a 0.34 m opening in the bottom wall and leaves through another one in the left wall. Measured on the track, the exit is 1.72 m ahead of and 1.77 m to the left of the entrance, facing left. These are parameters; the real arena may differ.

Steps:
1. **Enter** (tunnel sign < 0.6 m): follow the lane at 0.08 m/s. The lines end about 0.4 m before the entrance. From there the robot steers to the middle of the opening: halfway between the nearest wall points ahead on the left and on the right. Driving straight on along the road heading instead brushed the wall end when the robot came in 5° off.
   - When the lidar sees walls closer than 0.30 m on both sides, the robot is in the entrance opening.
   - The room direction is a line fitted to the long wall on the right of the entrance (the mean heading on the road before is the fallback). A few degrees of error would move the exit about 15 cm.
   - The exit position is fixed from here (odometry), and the robot drives 0.2 m straight on through the opening.
2. **Cross:** every scan goes into an occupancy grid in odometry (0.03 m cells; a cell is occupied after 2 hits). Each scan is placed with the robot pose at the scan's own time: while turning, the latest pose smeared the walls.
   - Every 0.5 s, A* plans a path to 0.3 m beyond the exit opening.
   - Cells closer than 0.11 m to an occupied cell are blocked (burger half width 0.089 + 2 cm). Closer than 0.30 m, they cost more (distance transform), so the path keeps to the middle of free space.
   - The path must stay inside the room: ahead of the entrance, before the exit wall, with a 0.4 m margin on the open sides, or in the exit opening. Unexplored cells count as free, so without this the shortest path led back out of the entrance and around the room.
   - If the goal cell is blocked (the opening is a few cm off), the nearest free cell within 0.3 m is the goal.
   - The path is followed by pure pursuit (0.2 m ahead). Heading errors above 0.8 rad are turned on the spot when nothing is closer than 0.16 m.
3. **Exit:** 0.1 m beyond the exit opening, normal lane following takes over.

First tries steered by free directions alone (a vector field histogram): the robot crept along an obstacle, swung between its two sides, and lost its odometry heading turning on the spot. The grid and A* replaced it.

## Files
- `templates/sim/`: plates and plate masks cut from the ROBOTIS sign textures
  (`scripts/make_sim_templates.py`; © ROBOTIS, Apache-2.0) and the plate sizes.
- `config/missions_sim.yaml`, `config/missions_real.yaml` (draft).
- `test/`: mission switch, sign and light confirmation, the state machine, the traffic light
  mission (approach, wait, go only at a green start, light lost, too long), the intersection
  (arrow read and locked, far or tied arrows, no arrow, circle fit, bend only on the inside,
  the turn follows its circle on both sides and corrects a start off it, the left-branch
  sequence), construction (barrier faces from a simulated scan, the path through the gaps,
  road direction independent of the heading, the lidar trigger, closed loop through the
  slalom without contact), parking (the aisle seen from either yellow line, the centre line
  correction, the parked robot's side from a simulated scan and the slot depth, stopping at
  the slots and looking when it was not seen while driving, wait and reverse), level
  crossing (bar down / up on drawn scenes, distance, STOP / no-entry / lamp rejected; wait
  while down, pass after it went up near, bar up on arrival waits a cycle, up seen from far
  not trusted, no bar), tunnel (A* through a drawn room keeps clear of the obstacle and goes
  through the exit opening, blocked goal, allowed cells, pursuit point and frames), lamps on drawn scenes
  (3 colours, floor behind the green lamp, lane dash and STOP plate rejected), detection of synthetic signs
  (rules and template, all 8 signs), left/right with the side-face strip, a sign seen 50°
  aside, lamp and bar rejected, distance, cut signs, and flake8.
