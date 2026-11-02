"""T08.1: mission manager logic (no ROS): which mission runs, and what the robot must do.

State machine
  LANE ──(trigger of an enabled mission)──> <mission> ──(mission done)──> LANE
  A mission whose essential part is done (preemptible(), e.g. the intersection after its first
  turn) ends early when the trigger of the next mission (lap order) is met: that one starts.
  With lap_order, after a mission only the next one or two enabled missions may start (one
  can be missed); before the first one, any. A mission that gave up without doing its job
  (light lost, no bar, no tunnel entrance, no arrow: a wrong trigger) does not count.
  Only one mission runs at a time. A finished mission cannot start again for `cooldown` s
  (its sign is often still in view). Missions switched off in `missions` never start: their
  signs are ignored, so the robot just follows the lane there.

Triggers
  A sign counts when it was detected closer than `trigger_distance` in at least `confirm`
  of the last `window` s (one wrong frame does not start a mission). The traffic light has no
  sign: its colour counts when seen closer than `light_range` in `light_confirm` frames of the
  last `light_window` s, and not to the left (other roads); any confirmed light starts the
  traffic light mission (T08.2), once per lap (again only after another mission finished).
  The level crossing (T08.6) starts at the stop sign or at the bar seen down closer than
  `level_trigger`, also once per lap (the bar and the sign are seen again after passing).
  The construction zone (T08.4) also starts from the lidar: two parallel barrier faces ahead.

Output: a Command for the lane follower (autorace_interfaces/DriveCommand)
  follow (optional speed limit, minimum speed, one line only) | stop | external (v, w from the
  mission).

Each mission is a class with start(now, world) and step(now, world) -> Command or None (done).
Until a mission is implemented (T08.2-T08.7) a placeholder runs: slow down for a few seconds,
so the whole chain sign -> manager -> lane follower can be tested.
"""
from collections import defaultdict, deque
from dataclasses import dataclass, field
import math

from autorace_missions.construction import BarrierParams, faces, scan_points
from autorace_missions.names import MISSION_SIGN, parse_missions
import numpy as np


@dataclass
class ManagerParams:
    missions: str = 'all'
    trigger_distance: float = 0.6    # m, the sign must be this close to start a mission
    intersection_trigger: float = 0.8  # m, the same for the intersection sign (it stands level
    #                                    with the fork: the robot must see the fork from it;
    #                                    from the traffic-light stop line the sign is 0.99 m)
    intersection_max_bearing: float = 0.0  # rad, the sign must be on the right (> 0: left):
    #                                    from the traffic light it is seen to the left
    window: float = 1.0              # s
    confirm: int = 3                 # detections in the window
    cooldown: float = 20.0           # s, before the same mission can start again
    lap_order: bool = True           # after a mission, only the next one or two enabled missions
    #                                  (lap order) may start: a false sign elsewhere on the
    #                                  track does not start a wrong mission
    placeholder_speed: float = 0.05  # m/s, placeholder missions slow down ...
    placeholder_time: float = 4.0    # ... for this long
    light_range: float = 1.0         # m, lights further away are ignored
    light_window: float = 0.6        # s
    light_confirm: int = 2           # detections of the same colour in the window
    light_lost: float = 3.0          # s without the light while waiting: go on
    light_max_wait: float = 60.0     # s
    stop_distance: float = 0.30      # m, wait for green with the light this close (still in view)
    approach_speed: float = 0.05     # m/s, towards the waiting place
    go_window: float = 1.0           # s, go only if green started less than this ago
    pass_speed: float = 0.12         # m/s, at least this fast across the stop line (~3 s)
    light_max_bearing: float = 0.2   # rad, lights further left are not ours (other roads)
    light_clear: float = 4.0         # s after the light mission no other mission starts (the
    #                                  light is out of view ~2 s before the stop line)
    light_rearm: float = 150.0       # s, the light and level crossing missions run once per
    #                                  lap (their objects are seen again after passing): again
    #                                  only after another mission or this long
    intersection_speed: float = 0.08  # m/s, through the fork
    arrow_range: float = 1.2         # m, arrow signs further away are not counted
    arrow_confirm: int = 3           # detections of one arrow (more than of the other one)
    arrow_timeout: float = 30.0      # s without a readable arrow: give up (normal lane following)
    bend_turn: float = 1.2           # rad, the chosen line turns this much ...
    bend_length: float = 0.30        # ... within this length on the inside: a tight bend
    bend_radius_min: float = 0.06    # m, accepted radius of the circle fitted to the bend
    bend_radius_max: float = 0.20
    bend_line_start: float = 0.40    # m, the line must start less far ahead (own line)
    bend_min_bearing: float = 0.35   # rad, the bend centre must be this far to the inside
    bend_fit_range: float = 0.55     # m, only fits with the bend centre this close count
    bend_jump: float = 0.10          # m, later fits further from the bend centre are ignored
    bend_bearing: float = 1.2        # rad, the turn starts when the bend centre is this far to
    #                                  the side of the robot heading (nearly abeam) ...
    bend_distance: float = 0.26      # ... or this close to the robot
    entry_turn: float = 1.5          # rad, longest turn into the junction without the arrow
    turn_radius: float = 0.23        # m, around the bend centre (corner 0.12 + half lane)
    turn_speed: float = 0.06         # m/s
    turn_min: float = 1.0            # rad, a turn is at least this long ...
    turn_max: float = 3.8            # ... and at most this long (then the mission gives up)
    turn_align: float = 0.5          # rad, it ends with the line on its side and this parallel
    turn_gain: float = 3.0           # rad/m, heading correction per m off the circle
    turn_heading_gain: float = 2.0   # 1/s, turn rate per rad of heading error
    branch_bends: int = 2            # tight bends of the branch (into it and out of it) ...
    exit_distance: float = 0.30      # ... the mission ends this far after the last one
    branch_max_distance: float = 4.0  # m after the arrow: end anyway
    branch_line_points: int = 8      # the chosen line counts as seen with this many points (2 cm)
    branch_lost: float = 0.4         # s without the chosen line: blind arc towards its side
    construction_lidar: float = 1.2  # m, two barrier faces ahead within this distance, ...
    construction_near: float = 0.6   # ... the nearest one closer than this, start the mission
    #                                  (and the plan)
    #                                  (the construction sign is the hardest one to read)
    construction_align: float = 0.3  # rad, the plan starts with the robot this square to the
    #                                  barrier faces ...
    construction_speed: float = 0.05  # m/s, through the gaps
    construction_rotate: float = 0.4  # rad, larger heading errors: turn on the spot first
    construction_lookahead: float = 0.08  # m, pursuit along the path through the gaps
    construction_exit: float = -0.10  # m behind the back of the last barrier: done. -0.10 =
    #                                  at its front face: the road turns left right after it,
    #                                  and later the turn is too close to the camera to be seen
    #                                  (the lane follower drives on straight beside it)
    construction_max_time: float = 90.0  # s
    parking_speed: float = 0.08      # m/s, into the aisle, along it and out of it
    parking_side_min: float = 0.10   # m, the parked robot is looked for beside the aisle: this
    parking_side_max: float = 0.45   # ... far to the side of the robot (the slot centre is
    #                                  0.25 m from the aisle centre),
    parking_ahead_min: float = -0.15  # m, and this far ahead (the parking signs are further
    #                                  behind at the aisle entry)
    parking_ahead_max: float = 1.00
    parking_cluster_gap: float = 0.05  # m, scan points closer than this are one object ...
    parking_cluster_max: float = 0.20  # ... of at most this size, with at least
    parking_cluster_points: int = 3  # this many points
    parking_keep_away: float = 0.03  # m, drive this far off the aisle centre, away from the
    #                                  parked robot (room for turning on the spot)
    parking_slot_offset: float = 0.246  # m, slot centre beside the aisle centre line
    parking_body_offset: float = 0.029   # m, body centre behind base_footprint (burger)
    parking_depth_min: float = 0.12  # m, limits of the distance driven into the slot
    parking_depth_max: float = 0.40
    parking_slot_along: float = 0.77  # m from the entry corner centre along the aisle to the
    #                                  slot centres
    parking_look: float = 2.0        # s standing at the slots to find the parked robot
    parking_wait: float = 3.0        # s, standing in the slot
    parking_rotate: float = 0.6      # rad/s, turn on the spot towards / out of the slot
    #                                  (faster turns slip more)
    parking_corner_spacing: float = 0.45  # m, between the centres of the aisle's two corners
    #                                  (aisle 0.25 m + 2 x corner radius 0.1 m)
    parking_aisle_half: float = 0.127  # m, aisle centre to its lines (aisle 0.254 m)
    parking_view_angle_gain: float = 1.5   # 1/s per rad, steering by the aisle line in view
    parking_view_offset_gain: float = 4.0  # 1/s per m off the aisle centre
    parking_lookahead: float = 0.15  # m, pursuit along the aisle centre line
    parking_turn_done: float = 0.05  # rad, a corner turn ends this short of 90 deg
    parking_max_time: float = 120.0  # s
    level_trigger: float = 0.8       # m, a bar seen down this close also starts the mission
    level_max_bearing: float = 0.35  # rad, ... and this close to straight ahead (it lies across
    #                                  the robot's road; from the road after the parking, the
    #                                  bar on the road below is seen ~0.6 rad to the left)
    level_speed: float = 0.06        # m/s, towards the bar
    level_range: float = 1.2         # m, bars seen further away are ignored
    level_camera_x: float = 0.07     # m, camera ahead of base_footprint (sim burger)
    level_map_range: float = 1.0     # m, down bar sightings this close give its position
    level_wait_distance: float = 0.20  # m (camera -> bar), stop here while it is down (the
    #                                  robot front is then ~0.2 m before it)
    level_pole_distance: float = 0.50  # m (camera -> raised bar): stop here if the bar was up
    #                                  already when the robot came (time left unknown)
    level_go_distance: float = 0.45  # m (camera -> bar): pass after it went up only if it was
    #                                  last seen down from this close (~5 s to pass it)
    level_up_time: float = 3.0       # s without the bar seen down while waiting: it went up
    #                                  (seen up, the raised pole, counts at once)
    level_seen: float = 0.5          # s, a detection is recent this long
    level_pass_speed: float = 0.12   # m/s, at least this fast under the bar
    level_pass_distance: float = 0.45  # m driven after the bar was last seen ahead: passed
    level_max_wait: float = 40.0     # s, go on anyway
    level_max_distance: float = 1.8  # m without any bar seen: done (no bar)
    tunnel_lidar_trigger: bool = True  # the entrance opening seen by the lidar also starts it
    tunnel_trigger: float = 0.7      # m, ... with walls on both sides closer than this ahead,
    tunnel_gap: tuple = (0.25, 0.45)  # ... and this far apart (the opening is 0.34 m)
    tunnel_speed: float = 0.08       # m/s
    tunnel_exit_forward: float = 1.72  # m, exit opening centre from the entrance opening centre:
    tunnel_exit_left: float = 1.77   # ... ahead and to the left (measured on the track); the
    #                                  exit faces left (90 deg from the entrance)
    tunnel_out: float = 0.30         # m, the path goes to this far beyond the exit opening
    tunnel_done: float = 0.10        # m beyond the exit opening: done (lane following)
    tunnel_entrance: float = 0.30    # m, walls this close on both sides: in the entrance
    tunnel_into: float = 0.20        # m, straight on through the entrance opening
    tunnel_blind: float = 1.0        # m without lines and without the entrance: give up
    tunnel_line_points: int = 10     # lane lines shorter than this (2 cm points): lines ended
    tunnel_inflate: float = 0.11     # m, path cells this close to an obstacle are blocked
    #                                  (burger half width 0.089 + 2 cm; the openings are 0.34 m)
    tunnel_soft: float = 0.30        # m, closer than this the path costs more (keeps middle)
    tunnel_room_margin: float = 0.40  # m, the path may go this far right of the entrance and
    #                                  beyond the exit opening's row (the room is ~2 x 2 m)
    tunnel_replan: float = 0.5       # s
    tunnel_lookahead: float = 0.20   # m, pure pursuit on the path
    tunnel_rotate: float = 0.8       # rad, larger heading errors: turn on the spot first ...
    tunnel_rotate_room: float = 0.16  # ... if nothing is closer than this (corners swing out)
    tunnel_max_time: float = 120.0   # s


@dataclass
class Command:
    mode: str = 'follow'             # follow | stop | external
    speed_limit: float = 0.0         # m/s, follow only, <= 0: none
    min_speed: float = 0.0           # m/s, follow only: at least this fast (curves permitting)
    line: str = ''                   # follow only: '' both lines, 'yellow' or 'white' only
    v: float = 0.0                   # external only
    w: float = 0.0


@dataclass
class World:
    """What the missions know about the world (filled by the ROS node)."""

    signs: dict = field(default_factory=dict)   # name -> last (time, distance, bearing)
    pose: tuple = None                           # (x, y, yaw) in odom
    scan: object = None                          # latest LaserScan-like (ranges, angles)
    lane: object = None                          # latest Lane message
    lane_pose: tuple = None                      # robot pose (odom) when its image was taken
    scan_pose: tuple = None                      # robot pose (odom) when the scan was taken
    light: str = None                            # confirmed traffic light colour (T08.2)
    light_distance: float = None                 # m, latest near light detection


class SignTracker:
    """Remember recent detections; a sign is confirmed when seen often enough nearby."""

    def __init__(self, window, confirm):
        self.window, self.confirm = window, confirm
        self.seen = defaultdict(deque)           # name -> times of close detections

    def add(self, now, name, distance, max_distance):
        if 0 < distance <= max_distance:
            self.seen[name].append(now)
        self.forget(now)

    def forget(self, now):
        for times in self.seen.values():
            while times and now - times[0] > self.window:
                times.popleft()

    def confirmed(self, name, now):
        self.forget(now)
        return len(self.seen[name]) >= self.confirm

    def clear(self, name):
        self.seen[name].clear()


class Mission:
    """Base class. Subclasses set `name` and implement step()."""

    name = 'mission'

    def __init__(self, params):
        self.p = params
        self.started = None
        self.phase = 'start'

    def start(self, now, world):
        self.started = now
        self.phase = 'start'
        self.failed = False                     # True: it gave up without doing its job

    def step(self, now, world):
        """Return a Command, or None when the mission is finished."""
        raise NotImplementedError

    def preemptible(self):
        """Return True if the next mission's trigger may end this mission early."""
        return False


class Placeholder(Mission):
    """Stands for a mission that is not implemented yet: slow down for a while."""

    def __init__(self, params, name):
        super().__init__(params)
        self.name = name

    def step(self, now, world):
        if now - self.started > self.p.placeholder_time:
            return None
        self.phase = 'placeholder: slow'
        return Command('follow', self.p.placeholder_speed)


class MissionManager:

    def __init__(self, params=None, missions=None):
        """missions: {name: Mission instance} for the implemented ones (others: placeholder)."""
        self.p = params or ManagerParams()
        self.enabled = parse_missions(self.p.missions)
        self.missions = {m: (missions or {}).get(m) or Placeholder(self.p, m)
                         for m in self.enabled}
        self.tracker = SignTracker(self.p.window, self.p.confirm)
        self.lights = deque()                  # (time, colour) of near light detections
        self.light_distance = None             # (time, distance) of the latest one
        self.active = None
        self.last_done = None                  # the mission that ended last
        self.finished = {}                     # mission -> time it ended
        self.log = []                          # (time, text) of the state changes

    @property
    def state(self):
        if self.active is None:
            return 'lane'
        return f'{self.active.name}: {self.active.phase}'

    def add_sign(self, now, name, distance, bearing=0.0):
        limit = self.p.trigger_distance
        if name == 'bar_down':
            if abs(bearing) > self.p.level_max_bearing:
                return                         # a bar across another road
            limit = self.p.level_trigger
        if name == 'intersection':
            if bearing > self.p.intersection_max_bearing:
                return                         # seen from the traffic light, to the left
            limit = self.p.intersection_trigger
        self.tracker.add(now, name, distance, limit)

    def add_light(self, now, colour, distance, bearing=0.0):
        """Add a light detection ('' = none seen in that image)."""
        if colour and 0 < distance <= self.p.light_range and bearing <= self.p.light_max_bearing:
            self.lights.append((now, colour))
            self.light_distance = (now, distance)

    def light(self, now):
        """Return the confirmed light colour, or None."""
        while self.lights and now - self.lights[0][0] > self.p.light_window:
            self.lights.popleft()
        counts = {}
        for _, colour in self.lights:
            counts[colour] = counts.get(colour, 0) + 1
        if not counts:
            return None
        colour = max(counts, key=lambda c: (counts[c], c == self.lights[-1][1]))
        return colour if counts[colour] >= self.p.light_confirm else None

    def expected(self, after, count):
        """Return the next `count` enabled missions after `after` in lap order."""
        i = self.enabled.index(after)
        n = len(self.enabled)
        return [self.enabled[(i + k) % n] for k in range(1, min(count, n - 1) + 1)]

    def triggered(self, now, world, exclude=None, after=None, count=2):
        """Return the enabled mission whose trigger is met (lap order), or None.

        With lap_order, only the `count` missions following `after` (default: the mission that
        ended last) may start.
        """
        if now - self.finished.get('traffic_light', -1e9) < self.p.light_clear:
            return None                        # still crossing the stop line
        after = after or self.last_done
        allowed = self.expected(after, count) if self.p.lap_order and after else self.enabled
        for name in self.enabled:
            if name == exclude or name not in allowed:
                continue
            if now - self.finished.get(name, -1e9) < self.p.cooldown:
                continue
            if name in self.ONCE_PER_LAP and not self.armed(name, now):
                continue
            sign = MISSION_SIGN.get(name)
            if sign is not None and self.tracker.confirmed(sign, now):
                return name
            if name == 'level_crossing' and self.tracker.confirmed('bar_down', now):
                return name
            if name == 'traffic_light' and world.light is not None:
                return name
            if name == 'tunnel' and self.p.tunnel_lidar_trigger and self.opening_ahead(world):
                return name
            if name == 'construction':
                ahead = self.barriers_ahead(world)
                if len(ahead) >= 2 and min(ahead) <= self.p.construction_near:
                    return name
        return None

    def barriers_ahead(self, world):
        """Return the distances of the barrier faces (lidar) ahead.

        Only faces with another face parallel to them count (the barriers are parallel boxes
        across the road; this does not depend on the robot heading, which may still be turning
        out of the curve before the zone).
        """
        scan = world.scan
        if scan is None or world.pose is None:
            return []
        bp = BarrierParams()
        x, y, yaw = world.pose
        heading = np.array([math.cos(yaw), math.sin(yaw)])
        found = []
        for a, b in faces(scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                                      world.pose, bp), bp):
            c = (a + b) / 2 - (x, y)
            if c @ heading > 0 and np.linalg.norm(c) <= self.p.construction_lidar:
                found.append((float(np.linalg.norm(c)), (b - a) / np.linalg.norm(b - a)))
        return [d for d, u in found
                if any(abs(u @ v) > math.cos(0.35) for e, v in found if e != d)]

    def opening_ahead(self, world):
        """Return True if the lidar sees an opening ahead (the tunnel entrance).

        Wall points ahead on both sides (closer than tunnel_trigger), the nearest left and right
        ones tunnel_gap apart: the robot is in front of a narrow opening. The construction
        barriers can look alike: lap order keeps the two apart.
        """
        scan = world.scan
        if scan is None:
            return False
        r = np.asarray(scan.ranges, dtype=float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > 0.05)
        x, y = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        near = (x > 0.0) & (x < self.p.tunnel_trigger) & (np.abs(y) < 0.35)
        left, right = near & (y > 0.05), near & (y < -0.05)
        if not left.any() or not right.any():
            return False
        i = np.flatnonzero(left)[np.argmin(np.hypot(x[left], y[left]))]
        j = np.flatnonzero(right)[np.argmin(np.hypot(x[right], y[right]))]
        gap = math.hypot(x[i] - x[j], y[i] - y[j])
        return self.p.tunnel_gap[0] <= gap <= self.p.tunnel_gap[1]

    # missions whose object is still seen after passing it (from behind, from the next road)
    ONCE_PER_LAP = ('traffic_light', 'level_crossing')

    def armed(self, name, now):
        """Return True if a once-per-lap mission may start (again)."""
        done = self.finished.get(name)
        if done is None:
            return True
        others = [t for other, t in self.finished.items() if other != name]
        return now - done > self.p.light_rearm or any(t > done for t in others)

    def step(self, now, world):
        """Return the Command for the lane follower at time now."""
        world.light = self.light(now)
        world.light_distance = self.light_distance[1] if self.light_distance and \
            now - self.light_distance[0] < self.p.light_window else None
        if self.active is not None and self.active.preemptible():
            # the end of a mission can run into the next one (the left branch of the
            # intersection ends at the construction zone): its trigger takes over
            name = self.triggered(now, world, exclude=self.active.name,
                                  after=self.active.name, count=1)
            if name is not None:
                self.end(now, ' (next mission)')
        if self.active is None:
            name = self.triggered(now, world)
            if name is None:
                return Command('follow')
            self.active = self.missions[name]
            self.active.start(now, world)
            self.log.append((now, f'start {name}'))
        command = self.active.step(now, world)
        if command is None:
            self.end(now)
            return Command('follow')
        return command

    def end(self, now, why=''):
        """Finish the active mission."""
        name = self.active.name
        self.finished[name] = now
        for sign in (MISSION_SIGN.get(name), 'bar_down' if name == 'level_crossing' else None):
            if sign is not None:
                self.tracker.clear(sign)
        failed = getattr(self.active, 'failed', False)
        self.log.append((now, f'done {name}{why}' + (' (gave up)' if failed else '')))
        if not failed:
            self.last_done = name               # a mission that gave up (a wrong trigger)
            #                                     does not move the lap order on
        self.active = None
