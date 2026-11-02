"""T08.2+: the mission behaviours (no learning: rules on what the detectors report).

Each mission gets the World (signs, light, pose, scan, lane) and returns a Command for the lane
follower, or None when it is finished (see manager.py).
"""
import math

from autorace_missions.construction import BarrierMap
from autorace_missions.manager import Command, Mission
from autorace_missions.tunnel import clearance, GridPlanner, pursuit_point, scan_points_robot, \
    to_odom
import numpy as np


class TrafficLightMission(Mission):
    """Pass the traffic light only at the start of a green phase.

    The light stands beside the road: the camera loses it in the last ~0.2 m before the stop
    line, and the robot needs ~2 s to cross that part. So a green light is only trusted when
    the robot saw it turn green (then a whole green phase is ahead):
      approach  any light colour seen: creep on (approach_speed) until the light is closer
                than stop_distance (just before the blind part), unless green just started
      wait      stand still until the light turns from red / yellow to green
      go        follow the lane at >= pass_speed when green started less than go_window s ago and
                the robot was already at the waiting place when it started (from further away,
                even a few cm, the green time left is too short: it lasts ~5 s and the pass
                takes ~4.3 s from there); done when the light is out of view
    Safety: it also goes on when the light is lost for light_lost s, or after light_max_wait s.
    """

    name = 'traffic_light'

    def start(self, now, world):
        super().start(now, world)
        self.last_seen = now
        self.last_colour = None
        self.green_start = None
        self.green_near = False                 # at the waiting place when green started
        self.going = False

    def step(self, now, world):
        p = self.p
        colour = world.light
        near = world.light_distance is not None and world.light_distance <= p.stop_distance + 0.03
        if colour is not None:
            self.last_seen = now
            if colour == 'green' and self.last_colour in ('red', 'yellow'):
                self.green_start = now
                self.green_near = near
            self.last_colour = colour
        # from further away the robot needs more than the green time left
        fresh_green = (colour == 'green' and self.green_start is not None
                       and now - self.green_start < p.go_window and near and self.green_near)
        if self.going:
            if now - self.last_seen > 1.0:
                return None                            # light passed (out of view)
            self.phase = 'go'
            return Command('follow', min_speed=p.pass_speed)
        if fresh_green:
            self.going = True
            self.phase = 'go'
            return Command('follow', min_speed=p.pass_speed)
        if now - self.started > p.light_max_wait:
            self.phase = 'waited too long: go'
            return None
        if colour is None and now - self.last_seen > p.light_lost:
            self.phase = 'light lost: go'
            self.failed = True              # nothing done: not this mission
            return None
        if world.light_distance is not None and world.light_distance > p.stop_distance:
            self.phase = f'approach ({colour or "not seen"})'
            return Command('follow', p.approach_speed)
        self.phase = f'wait ({colour or "not seen"})'
        return Command('stop')


class BendTurns:
    """Tight bends of one lane line, taken on a circle around the bend centre.

    Used by the intersection and the parking missions: in a tight bend the line on the inside
    of the turn is out of view of the level camera (it sees the floor from ~0.2 m ahead), so a
    circle is fitted to the bend while it is in view (find_bend), and the robot later drives
    around its centre (centre_near, turn_command). The class using it sets self.p, self.line
    ('yellow' or 'white'), self.side (+1 left, -1 right), self.fits and self.centre.
    """

    def points(self, world, line):
        lane = world.lane
        if lane is None:
            return None
        points = lane.left if line == 'yellow' else lane.right
        return np.array([[q.x, q.y] for q in points]) if len(points) else None

    def line_visible(self, world, line, aligned=False):
        """Return True if the line ('yellow' or 'white') is in the latest lane message.

        aligned: the line must also be on its side of the robot (yellow left) and, near the
        robot, roughly parallel to it (within turn_align): the robot is then in the lane.
        """
        xy = self.points(world, line)
        if xy is None or len(xy) < self.p.branch_line_points:
            return False
        if not aligned:
            return True
        i = int(np.argmin(np.linalg.norm(xy, axis=1)))
        near = xy[max(0, i - 3):i + 4]
        dx, dy = near[-1] - near[0]
        parallel = math.atan2(abs(dy), abs(dx)) <= self.p.turn_align   # either direction
        return (xy[i, 1] > 0.0) == (line == 'yellow') and parallel

    def find_bend(self, world, line=None, side=None):
        """Fit a circle to a tight bend of the branch line; keep its centre in odometry.

        line, side: before the arrow is read, the yellow tip (left, +1) is already looked for.
        """
        p = self.p
        line = line or self.line
        side = side or self.side
        xy = self.points(world, line)
        pose = world.lane_pose or world.pose     # where the robot was when the image was taken
        if xy is None or len(xy) < 6 or pose is None:
            return
        if xy[0][0] > p.bend_line_start:
            return                              # not the robot's own line (e.g. the island)
        seg = np.diff(xy, axis=0)
        s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(seg, axis=1))])[:-1]
        heading = np.unwrap(np.arctan2(seg[:, 1], seg[:, 0]))
        for i in range(len(seg)):
            j = min(np.searchsorted(s, s[i] + p.bend_length), len(seg) - 1)
            if abs(heading[j] - heading[i]) >= p.bend_turn:
                break
        else:
            return
        # fit only the curved part (the window can start on a straight arm)
        turning = np.abs(np.diff(heading[i:j + 1])) > 0.25 * p.bend_turn * \
            np.diff(s[i:j + 1]) / p.bend_length
        k = np.nonzero(turning)[0]
        if len(k) < 3:
            return
        centre, radius = circle_fit(xy[i + k[0]:i + k[-1] + 3])
        if not p.bend_radius_min <= radius <= p.bend_radius_max or \
                side * centre[1] <= 0.0:
            return                              # not tight, or not on the inside
        if np.linalg.norm(centre) > p.bend_fit_range:
            return                              # fits from further away are less accurate
        if side * math.atan2(centre[1], centre[0]) < p.bend_min_bearing:
            return                              # nearly ahead: not the inside of our turn
        x, y, yaw = pose
        c, s_ = math.cos(yaw), math.sin(yaw)
        fit = (x + c * centre[0] - s_ * centre[1], y + s_ * centre[0] + c * centre[1])
        if self.centre is not None and math.dist(fit, self.centre) > p.bend_jump:
            # a jump: keep the fit made from nearer (more accurate), forget the others
            if math.dist(fit, (x, y)) >= math.dist(self.centre, (x, y)):
                return
            self.fits = []
        self.fits.append(fit)
        self.centre = tuple(np.median(np.array(self.fits[-15:]), axis=0))

    def centre_near(self, world, side=None, close=True):
        """Return True when the bend centre is nearly abeam on the inside, or close."""
        side = side or self.side
        if self.centre is None or world.pose is None:
            return False
        x, y, yaw = world.pose
        dx, dy = self.centre[0] - x, self.centre[1] - y
        bearing = math.atan2(dy, dx) - yaw
        bearing = math.atan2(math.sin(bearing), math.cos(bearing))
        return side * bearing >= self.p.bend_bearing or \
            (close and math.hypot(dx, dy) <= self.p.bend_distance)

    def turn_command(self, world, side=None):
        """Drive on the circle of turn_radius around the bend centre (side: +1 anticlockwise)."""
        p = self.p
        side = side or self.side
        v = p.turn_speed
        x, y, yaw = world.pose
        rx, ry = x - self.centre[0], y - self.centre[1]
        rho = math.hypot(rx, ry)
        tangent = math.atan2(side * rx, -side * ry)   # direction of travel
        # outside the circle: aim more towards the centre
        wanted = tangent + side * max(-0.6, min(0.6, p.turn_gain * (rho - p.turn_radius)))
        error = math.atan2(math.sin(wanted - yaw), math.cos(wanted - yaw))
        return Command('external', v=v,
                       w=side * v / p.turn_radius + p.turn_heading_gain * error)


class IntersectionMission(BendTurns, Mission):
    """Take the branch of the fork that the arrow sign shows.

    The AutoRace 2020 fork: the road turns left into a junction. The left branch turns 180 deg
    left around the tip of the yellow line, goes around the island and turns 90 deg left into
    the road after it. The right branch turns 90 deg right around a corner of the white line,
    goes around the island and turns 180 deg right around a bend of the white line. All these
    bends have a 0.12 m radius (lane centre 0.23 m). In each branch the yellow (left) line or
    the white (right) line continues through the merge into the next road, so following only
    that line keeps the branch. But in the tight bends that line is on the inside of the turn,
    where the level camera cannot see it (it sees the floor from ~0.2 m ahead).
      look    slow down (intersection_speed) and count the left / right arrow detections
              closer than arrow_range; an arrow is read when it has arrow_confirm detections
              and more than the other one. The choice is then locked (the arrow sign is seen
              from the side later, or the other branch's signs come into view). Meanwhile
              the robot already looks for the yellow tip (bend, below): the intersection
              sign stands level with the tip, which leaves the camera view soon after the
              sign is close. In a lap the arrow sign is out of view from the end of the curve
              before the fork until the fork itself, so it is often read only there: if the
              tip centre is abeam and no arrow is read yet, the robot starts the turn around
              the tip anyway: the road itself bends 90 deg left around it into the junction,
              for both branches, and the arrow comes into view after ~45 deg. Left: the turn
              goes on. Right: it ends there and the white line is followed. Without an arrow
              after entry_turn, the robot stops (the sign is then straight ahead).
      follow  follow only the chosen line: yellow (left) or white (right). Left: the white
              line until the first bend, because it is the outer line of the road's left turn
              into the junction (following the yellow tip pulls the robot across it).
      bend    while the chosen line is in view ahead, look for a tight bend on the inside:
              the line turns by bend_turn within bend_length. A circle fitted to the curved
              points of that part gives the centre of the turn (kept in odometry, median of
              the fits). Only fits on the inside count (left for yellow, right for white), and
              only on a line that starts less than bend_line_start ahead of the robot, i.e. the
              robot's own lane line, and whose centre is at least bend_min_bearing to the
              inside: the island at the fork also ends in a yellow U, a separate line ahead
              (its centre is seen at ~13 deg, the tip's at 35-55 deg). Fits use the robot
              pose at the time of the image, and only those made from nearer than
              bend_fit_range count (the first fits from ~0.6 m away can be ~0.12 m off; the
              near ones are within ~2 cm). A fit more than
              bend_jump from the centre is ignored, unless it is nearer to the robot than that
              centre: then it replaces the earlier fits.
      turn    when the bend centre is nearly abeam (bend_bearing) or close (bend_distance),
              the robot drives on the circle of turn_radius around it, with feedback on the
              distance to the centre and on the heading (a start a bit off is corrected),
              until the line is seen again on its side and nearly parallel (turn_align), after
              at least turn_min (before that the far part of the line is seen at an angle).
      end     exit_distance after the branch_bends-th turn, or branch_max_distance after the
              arrow; then normal lane following.
    Fallback: when the chosen line is lost for branch_lost s outside a turn and the bend's
    centre is known (the line often bends out of view before the centre is abeam), the robot
    goes straight on until the centre is abeam, then turns around it. Otherwise it drives an
    arc of turn_radius towards the arrow side until the line is seen again (except on the left
    before the first turn: a blind arc there would cross the tip). Such an arc counts as a turn
    (a bend of the branch whose centre was not fitted, e.g. the corner of the right branch at
    the fork): otherwise the mission would go on following one line into the next road.
    Without a readable arrow for arrow_timeout s, the mission ends (normal lane following).
    """

    name = 'intersection'
    ARROWS = ('left', 'right')

    def preemptible(self):
        """After the first turn the branch is taken: the next mission may take over.

        Only once the next bend is seen (or after a second turn): on the left branch, the
        lidar sees the construction barriers across the island from its straight part, long
        before the branch leads to them.
        """
        return self.turns >= 2 or (self.turns >= 1 and self.centre is not None)

    def start(self, now, world):
        super().start(now, world)
        self.votes = dict.fromkeys(self.ARROWS, 0)
        self.last_time = {a: (world.signs.get(a) or (now,))[0] for a in self.ARROWS}
        self.direction = None
        self.side = 0.0                         # +1 left (anticlockwise turns), -1 right
        self.driven = 0.0                       # m since the arrow was read
        self.since_turn = 0.0                   # m since the last turn
        self.last_pose = None
        self.line_seen = now
        self.turns = 0                          # turns done
        self.fits = []                          # bend centres fitted, odom (x, y)
        self.centre = None                      # centre of the coming turn, odom
        self.turning = False
        self.arc = None                         # rad turned in the current turn / arc

    # ---------------------------------------------------------------- arrow
    def count_arrows(self, world):
        for arrow in self.ARROWS:
            seen = world.signs.get(arrow)
            if seen is None or seen[0] <= self.last_time[arrow]:
                continue
            self.last_time[arrow] = seen[0]
            if 0 < seen[1] <= self.p.arrow_range:
                self.votes[arrow] += 1

    def read_arrow(self):
        best = max(self.ARROWS, key=self.votes.get)
        other = self.votes['right' if best == 'left' else 'left']
        if self.votes[best] >= self.p.arrow_confirm and self.votes[best] > other:
            return best
        return None

    # ---------------------------------------------------------------- geometry
    @property
    def line(self):
        """Return the line of the branch: yellow (left) or white (right)."""
        return 'yellow' if self.direction == 'left' else 'white'

    def odometry(self, world):
        """Add the distance driven (and the angle turned in a turn / arc) since the last step."""
        if world.pose is None:
            return
        if self.last_pose is not None:
            step = math.hypot(world.pose[0] - self.last_pose[0],
                              world.pose[1] - self.last_pose[1])
            self.driven += step
            self.since_turn += step
            if self.arc is not None:
                turn = world.pose[2] - self.last_pose[2]
                self.arc += abs(math.atan2(math.sin(turn), math.cos(turn)))
        self.last_pose = world.pose

    # ---------------------------------------------------------------- step
    def step(self, now, world):
        p = self.p
        self.odometry(world)
        if self.direction is None:
            self.count_arrows(world)
            self.direction = self.read_arrow()
            if self.direction is None:
                # the tip is in view only shortly: already fit it while the arrow is read
                self.find_bend(world, 'yellow', 1.0)
                if now - self.started > p.arrow_timeout:
                    self.phase = 'no arrow read'
                    self.failed = True              # nothing done: not this mission
                    return None
                votes = '({left} left, {right} right)'.format(**self.votes)
                if self.arc is None and self.centre_near(world, 1.0, close=False):
                    self.arc = 0.0              # start the road's left bend into the junction
                if self.arc is not None:
                    if self.arc < p.entry_turn:
                        self.phase = f'bend into the junction, look for the arrow {votes}'
                        return self.turn_command(world, 1.0)
                    self.phase = f'wait in the junction for the arrow {votes}'
                    return Command('stop')
                self.phase = f'look for the arrow {votes}'
                return Command('follow', p.intersection_speed)
            self.side = 1.0 if self.direction == 'left' else -1.0
            if self.direction == 'right':
                self.fits, self.centre = [], None   # the yellow tip is not needed
                self.arc = None                 # end of the bend into the junction: follow
                #                                 the white line into the right branch
            elif self.arc is not None:
                self.turning = True             # left: the bend goes on around the tip
            self.driven = 0.0                   # branch_max_distance counts from here
            self.line_seen = now
        if self.driven > p.branch_max_distance:
            return None
        if self.turning:
            if self.arc >= p.turn_min and self.line_visible(world, self.line, aligned=True):
                self.turning, self.arc, self.line_seen = False, None, now
                self.turns += 1
                self.since_turn = 0.0
                self.fits, self.centre = [], None
            elif self.arc > p.turn_max:
                self.phase = f'{self.line} line not found after the turn'
                return None
            else:
                self.phase = f'{self.direction}: turn {self.turns + 1} around the {self.line} line'
                return self.turn_command(world)
        if self.turns >= p.branch_bends:
            if self.since_turn >= p.exit_distance:
                return None
        else:
            self.find_bend(world)
            if self.centre_near(world):
                self.turning, self.arc = True, 0.0
                return self.turn_command(world)
        follow = 'white' if self.direction == 'left' and self.turns == 0 else self.line
        if self.line_visible(world, follow):
            self.line_seen = now
            if self.arc is not None:
                self.turns += 1                 # a bend of the branch taken by the fallback
                self.since_turn = 0.0
                self.fits, self.centre = [], None
            self.arc = None
        elif self.arc is not None or now - self.line_seen > p.branch_lost:
            if self.arc is None and self.centre is not None:
                # the line bends away out of view at a bend that was fitted: go straight on
                # until its centre is abeam, then turn around it
                if self.centre_near(world, close=False):
                    self.turning, self.arc = True, 0.0
                    return self.turn_command(world)
                self.phase = f'{self.direction}: {follow} line lost, to the bend'
                return Command('external', v=p.turn_speed, w=0.0)
            if self.direction == 'left' and self.turns == 0:
                # the white line bends away at the fork and the tip was not seen: no blind arc
                # (it would cross the tip)
                self.phase = 'left: white line lost before the fork, tip not seen'
                return Command('follow', p.intersection_speed, line=follow)
            if self.arc is None:
                self.arc = 0.0
            if self.arc > p.turn_max:
                self.phase = f'{follow} line not found again'
                return None
            self.phase = f'{self.direction}: {follow} line lost, arc'
            v = p.turn_speed
            return Command('external', v=v, w=self.side * v / p.turn_radius)
        bend = '' if self.centre is None else ', bend ahead'
        self.phase = f'{self.direction}: {follow} line (turns {self.turns}{bend})'
        return Command('follow', p.intersection_speed, line=follow)


class ConstructionMission(Mission):
    """Drive through the construction zone: a slalom between three barriers (lidar).

    The barriers are mapped from the lidar and a path through the gaps is planned
    (construction.py); both are updated with every scan, because the third barrier is hidden
    behind the first one at the start.
      approach  follow the lane slowly into the zone. Barrier faces seen from far away or
                at a steep angle (the robot still turning into the zone) are poor, so the
                plan starts only when the robot is aligned with the faces (within
                construction_align) and the nearest face is closer than construction_near;
                the barrier map is then started again from there
      gaps      follow the path (polyline through the waypoints) by pursuit: steer to the
                point construction_lookahead further along the path than the robot's nearest
                point on it, so the robot lines up on each gap's centre line before the
                barrier; turn on the spot when the heading error is larger than
                construction_rotate
      done      construction_exit behind the back of the last barrier (default: at its front
                face, while the road's turn after it is still in view); then normal lane
                following (also after construction_max_time)
    The lane follower still stops for an obstacle closer than 0.10 m straight ahead.
    """

    name = 'construction'

    def start(self, now, world):
        super().start(now, world)
        self.map = BarrierMap()
        self.planning = False
        self.last_scan = None

    def aligned(self, pose):
        """Return True if the robot faces the mapped barriers squarely, the nearest one close."""
        road, _ = self.map.road()
        here = np.array(pose[:2])
        heading = np.array([math.cos(pose[2]), math.sin(pose[2])])
        near = [(m.centre - here) @ road for m in self.map.barriers]
        near = [d for d in near if d > 0]
        return bool(near) and min(near) <= self.p.construction_near and \
            heading @ road >= math.cos(self.p.construction_align)

    def step(self, now, world):
        p = self.p
        if now - self.started > p.construction_max_time:
            self.phase = 'too long'
            return None
        scan, pose = world.scan, world.pose
        if pose is None:
            return Command('stop')
        if scan is not None and scan is not self.last_scan:
            self.last_scan = scan
            if not self.planning and self.map.barriers and self.aligned(pose):
                self.planning = True
                self.map = BarrierMap()             # again, from good views only
            self.map.add_scan(scan.ranges, scan.angle_min, scan.angle_increment, pose)
        if not self.planning or not self.map.barriers:
            self.phase = f'approach ({len(self.map.barriers)} barriers seen)'
            return Command('follow', p.construction_speed)
        road, _ = self.map.road()
        here = np.array(pose[:2])
        s_here = here @ road
        if s_here > self.map.last_end() + p.construction_exit:
            return None                             # lane following takes the road's turn
        target = pursuit_target(here, self.map.waypoints(pose), road, p.construction_lookahead)
        dx, dy = target - here
        error = math.atan2(dy, dx) - pose[2]
        error = math.atan2(math.sin(error), math.cos(error))
        n = len(self.map.barriers)
        if abs(error) > p.construction_rotate:
            self.phase = f'turn to the next gap ({n} barriers)'
            return Command('external', v=0.0, w=max(-1.2, min(1.2, 2.0 * error)))
        self.phase = f'through the gaps ({n} barriers)'
        return Command('external', v=p.construction_speed,
                       w=max(-1.2, min(1.2, 2.5 * error)))


def pursuit_target(here, waypoints, road, lookahead):
    """Point lookahead further along the polyline than the robot's nearest point on it.

    Only the part of the path ahead of the robot (along the road) is used; behind the last
    waypoint the path goes straight on along the road.
    """
    s_here = here @ road
    path = [w for w in waypoints if w @ road > s_here - 0.15]
    if not path:
        return here + lookahead * road
    path = np.array(path + [path[-1] + 0.3 * road])
    seg = np.diff(path, axis=0)
    length = np.linalg.norm(seg, axis=1)
    t = np.clip(np.einsum('ij,ij->i', here - path[:-1], seg) / np.maximum(length ** 2, 1e-9),
                0, 1)
    dist = np.linalg.norm(path[:-1] + t[:, None] * seg - here, axis=1)
    i = int(np.argmin(dist))
    s = np.concatenate([[0.0], np.cumsum(length)])
    goal = s[i] + t[i] * length[i] + lookahead
    j = min(int(np.searchsorted(s, goal)) - 1, len(seg) - 1)
    j = max(j, 0)
    u = min(1.0, (goal - s[j]) / max(length[j], 1e-9))
    return path[j] + u * seg[j]


def circle_fit(points):
    """Least-squares circle through points (algebraic fit): (centre, radius)."""
    mean = points.mean(axis=0)
    q = points - mean
    a = np.column_stack([q, np.ones(len(q))])
    (d, e, f), *_ = np.linalg.lstsq(a, -(q ** 2).sum(axis=1), rcond=None)
    centre = np.array([-d / 2, -e / 2])
    r2 = centre @ centre - f
    return centre + mean, (math.sqrt(r2) if r2 > 0 else math.inf)


class ParkingMission(BendTurns, Mission):
    """Park in the free slot of the parking area, wait, and drive out again.

    The AutoRace 2020 parking area: from the road, a 0.25 m wide aisle goes off to the left
    (the road's yellow line turns into it around a corner of ~0.1 m radius). At its end there
    are two slots, one on each side of the aisle (0.24 m wide, 0.5 m long, along the aisle);
    a TurtleBot is parked in one of them. The aisle has yellow lines on both sides, so it is
    driven by geometry, from the fitted corner and the road direction:
      enter     follow the lane slowly; the road direction is the mean heading meanwhile.
                Fit the yellow corner into the aisle (BendTurns); when its centre is abeam,
                drive around it until the robot has turned 90 deg from the road
      aisle     drive along the aisle centre line (turn_radius from the corner centre, at 90
                deg to the road) by pursuit. The fitted corner can be a few cm off along the
                road, i.e. across the aisle: the centre line is corrected from the yellow
                line of the aisle beside the robot (measure_aisle). The lidar looks for the
                parked robot: a small cluster of scan points beside the aisle, ahead. The
                robot then keeps parking_keep_away off the centre, away from it (turning on
                the spot, the rear corners swing out). The robot stops when it is abeam, or
                parking_slot_along after the entry corner. Driving, the robot pitches a little
                and the lidar beam often misses the parked robot's lidar (the only part of it
                at the beam's height) until it is close: if it was not seen, the robot stands
                still for up to parking_look and looks again. The free slot is the other one
      in        turn on the spot by 90 deg towards the free slot and drive into it, until the
                body centre is parking_slot_offset beside the aisle centre line (the lidar
                centre of the parked robot is a few cm off: it only gives the side); without
                a parked robot the left slot
      park      stand still for parking_wait
      out       reverse out of the slot, turn on the spot to face back down the aisle
      exit      drive back down the aisle steered by the aisle line in view (aisle_view; the
                odometry heading is a few degrees off after turning on the spot twice; the
                one-line follower can take the wrong one of the two yellow lines) and fit the
                corner where the aisle's other yellow line turns left onto the road. Without a
                fit, the corner is expected parking_corner_spacing from the entry corner. When
                its centre is abeam, drive around it until the robot faces along the road
                again; then normal lane following
    """

    name = 'parking'
    line = 'yellow'
    side = 1.0                                  # both corners are left turns
    lidar_x = -0.032                            # m, lidar position in base_footprint (burger)

    def start(self, now, world):
        super().start(now, world)
        self.stage = 'enter'
        self.fits, self.centre = [], None
        self.headings = []                      # (cos, sin) of the heading while entering
        self.road = None                        # road direction (yaw)
        self.last_pose = None
        self.driven = 0.0                       # m in the current stage
        self.parked = []                        # parked robot centres seen, odom
        self.free = 1.0                         # +1 left slot, -1 right slot
        self.depth = 0.0
        self.since = now                        # start of the current stage
        self.centres = []                       # aisle centre points seen (odom)
        self.turns_seen = []                    # aisle direction errors seen (rad)

    def next_stage(self, now, stage):
        self.stage, self.since, self.driven = stage, now, 0.0

    def odometry(self, world):
        """Add the distance driven since the last step."""
        if self.last_pose is not None:
            self.driven += math.hypot(world.pose[0] - self.last_pose[0],
                                      world.pose[1] - self.last_pose[1])
        self.last_pose = world.pose

    @property
    def aisle(self):
        """Aisle direction (yaw): 90 deg from the road, corrected by the aisle lines seen."""
        fix = float(np.median(self.turns_seen[-15:])) if self.turns_seen else 0.0
        return self.road + math.pi / 2 + fix

    def aisle_frame(self):
        """Return a point on the aisle centre line, its direction and the exit corner centre.

        The point is level with the entry corner. Without aisle lines seen it is turn_radius
        from the corner centre; the fitted corner can be a few cm off along the road, i.e.
        across the aisle, so the centre points seen are used when there are some.
        """
        d = np.array([math.cos(self.aisle), math.sin(self.aisle)])
        right = np.array([d[1], -d[0]])
        entry = np.array(self.centre_in)
        point = entry + self.p.turn_radius * right
        if self.centres:
            point = np.median(np.array(self.centres[-15:]), axis=0)
            point = point + ((entry - point) @ d) * d
        return point, d, point + (self.p.parking_corner_spacing - self.p.turn_radius) * right

    def aisle_view(self, world):
        """Return (angle, offset) of the aisle seen by the camera, or None.

        Both sides of the aisle are yellow lines, and the lane detector reports one of them:
        the line's angle in the robot frame is the robot's heading error, and its side gives
        which line it is, so the aisle centre is parking_aisle_half beside it (offset: left +).
        """
        xy = self.points(world, 'yellow')
        if xy is None:
            return None
        xy = xy[(xy[:, 0] > 0.05) & (xy[:, 0] < 0.45)]
        if len(xy) < 6:
            return None
        mean = xy.mean(axis=0)
        _, _, vt = np.linalg.svd(xy - mean, full_matrices=False)
        u = vt[0] if vt[0][0] >= 0 else -vt[0]
        angle = math.atan2(u[1], u[0])
        if abs(angle) > 0.4:
            return None                         # not a line along the aisle
        y0 = mean[1] - mean[0] * u[1] / u[0]    # the line abeam of the robot
        if not 0.01 <= abs(y0) <= 0.25:
            return None
        return angle, y0 - math.copysign(self.p.parking_aisle_half, y0)

    def measure_aisle(self, world):
        """Correct the aisle centre line (odom) from the aisle seen by the camera.

        Both the position (the fitted corner can be a few cm off) and the direction (the road
        direction is the mean heading while entering, a few degrees off) are measured.
        """
        view = self.aisle_view(world)
        if view is None:
            return
        angle, offset = view
        x, y, yaw = world.pose
        error = angle + yaw - (self.road + math.pi / 2)
        error = math.atan2(math.sin(error), math.cos(error))
        if abs(error) > 0.3:
            return
        self.turns_seen.append(error)
        self.centres.append((x - offset * math.sin(yaw), y + offset * math.cos(yaw)))

    def along(self, world, direction, right=0.0):
        """Command following the aisle centre line (direction +1 in, -1 out) by pursuit.

        right: follow a line this far right of the centre line instead (in the aisle frame).
        """
        point, d, _ = self.aisle_frame()
        point = point + right * np.array([d[1], -d[0]])
        d = direction * d
        here = np.array(world.pose[:2])
        target = point + ((here - point) @ d + self.p.parking_lookahead) * d
        dx, dy = target - here
        return self.hold(world, math.atan2(dy, dx), self.p.parking_speed)

    def find_parked(self, world):
        """Add the parked robot's centre (odom) if the scan shows it beside the aisle."""
        scan, p = world.scan, self.p
        if scan is None:
            return
        r = np.asarray(scan.ranges, dtype=float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > 0.05)
        xy = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1)
        keep = (np.abs(xy[:, 1]) >= p.parking_side_min) & \
            (np.abs(xy[:, 1]) <= p.parking_side_max) & \
            (xy[:, 0] >= p.parking_ahead_min) & (xy[:, 0] <= p.parking_ahead_max)
        xy = xy[keep]
        if len(xy) < p.parking_cluster_points:
            return
        breaks = np.nonzero(np.linalg.norm(np.diff(xy, axis=0), axis=1) > p.parking_cluster_gap)
        best = None
        for c in np.split(xy, breaks[0] + 1):
            size = np.linalg.norm(c.max(axis=0) - c.min(axis=0))
            if len(c) >= p.parking_cluster_points and size <= p.parking_cluster_max:
                centre = c.mean(axis=0)
                # the lidar sees the near side of the round lidar of the parked robot
                centre = centre + 0.04 * centre / np.linalg.norm(centre)
                if best is None or np.linalg.norm(centre) < np.linalg.norm(best):
                    best = centre
        if best is None:
            return
        x, y, yaw = world.pose
        c, s = math.cos(yaw), math.sin(yaw)
        lx, ly = x + self.lidar_x * c, y + self.lidar_x * s
        self.parked.append((lx + c * best[0] - s * best[1], ly + s * best[0] + c * best[1]))

    @property
    def parked_centre(self):
        """Median of the parked robot centres seen (odom), or None."""
        return np.median(np.array(self.parked[-20:]), axis=0) if self.parked else None

    def rotate_to(self, world, yaw):
        """Command turning on the spot towards yaw; None when reached."""
        error = math.atan2(math.sin(yaw - world.pose[2]), math.cos(yaw - world.pose[2]))
        if abs(error) < 0.03:
            return None
        w = max(-self.p.parking_rotate, min(self.p.parking_rotate, 2.5 * error))
        return Command('external', v=0.0, w=w if abs(w) > 0.3 else math.copysign(0.3, w))

    def hold(self, world, yaw, v):
        """Command driving straight along yaw (forward v > 0, backward v < 0)."""
        error = math.atan2(math.sin(yaw - world.pose[2]), math.cos(yaw - world.pose[2]))
        return Command('external', v=v, w=max(-0.8, min(0.8, 2.0 * error)))

    def turned(self, world, yaw):
        """Return True when the robot heading has reached yaw (turning left)."""
        error = math.atan2(math.sin(yaw - world.pose[2]), math.cos(yaw - world.pose[2]))
        return error <= self.p.parking_turn_done

    def step(self, now, world):
        p = self.p
        if now - self.started > p.parking_max_time:
            self.phase = 'too long'
            return None
        if world.pose is None:
            return Command('stop')
        self.odometry(world)
        if self.stage == 'enter':
            if self.centre is None or not self.centre_near(world):
                self.headings.append((math.cos(world.pose[2]), math.sin(world.pose[2])))
                self.find_bend(world)
                bend = 'corner ahead at ({:.2f}, {:.2f})'.format(*self.centre) \
                    if self.centre is not None else 'look for the corner'
                self.phase = f'enter: {bend}'
                return Command('follow', p.parking_speed)
            c, s = np.mean(self.headings[-50:], axis=0)
            self.road = math.atan2(s, c)
            self.centre_in = self.centre
            self.next_stage(now, 'turn in')
        if self.stage == 'turn in':
            if not self.turned(world, self.aisle):
                self.phase = 'turn into the aisle around ({:.2f}, {:.2f})'.format(*self.centre)
                return self.turn_command(world)
            self.fits, self.centre = [], None   # the exit corner is fitted later
            self.next_stage(now, 'aisle')
        if self.stage == 'aisle':
            self.measure_aisle(world)
            self.find_parked(world)
            here = np.array(world.pose[:2])
            point, d, _ = self.aisle_frame()
            left = np.array([-d[1], d[0]])
            parked = self.parked_centre
            at_slot = (here - np.array(self.centre_in)) @ d >= p.parking_slot_along
            if not at_slot and (parked is None or (parked - here) @ d > 0.0):
                seen = 'parked robot at ({:.2f}, {:.2f})'.format(*parked) \
                    if parked is not None else 'look for the parked robot'
                self.phase = f'aisle: {seen}'
                # keep away from the parked robot: turning on the spot, the rear corners
                # swing out to 0.135 m from the wheel axle
                away = 0.0 if parked is None else \
                    math.copysign(p.parking_keep_away, (parked - here) @ left)
                return self.along(world, 1.0, away)
            self.next_stage(now, 'look')
        if self.stage == 'look':
            # standing still: driving, the robot pitches and the lidar beam misses the
            # parked robot's lidar (the only part of it at the beam's height) further away
            here = np.array(world.pose[:2])
            point, d, _ = self.aisle_frame()
            left = np.array([-d[1], d[0]])
            parked = self.parked_centre
            if parked is None and now - self.since < p.parking_look:
                self.find_parked(world)
                self.phase = 'at the slots: look for the parked robot'
                return Command('stop')
            # the free slot is on the other side (none parked: the left one)
            self.free = 1.0 if parked is None or (parked - here) @ left < 0 else -1.0
            # slot centre beside the aisle centre line; the body centre is behind base_footprint
            self.depth = float(np.clip(
                self.free * ((point - here) @ left) + p.parking_slot_offset +
                p.parking_body_offset, p.parking_depth_min, p.parking_depth_max))
            self.next_stage(now, 'turn to the slot')
        slot = 'left' if self.free > 0 else 'right'
        towards_slot = self.aisle + self.free * math.pi / 2
        if self.stage == 'turn to the slot':
            self.phase = f'turn to the {slot} slot'
            command = self.rotate_to(world, towards_slot)
            if command is not None:
                return command
            self.next_stage(now, 'into the slot')
        if self.stage == 'into the slot':
            if self.driven < self.depth:
                self.phase = f'into the {slot} slot ({self.depth:.2f} m)'
                # slow down at the end: stop at the depth, not a braking distance behind it
                v = min(p.parking_speed, max(0.02, 1.2 * (self.depth - self.driven)))
                return self.hold(world, towards_slot, v)
            self.next_stage(now, 'parked')
        if self.stage == 'parked':
            if now - self.since < p.parking_wait:
                self.phase = f'parked in the {slot} slot'
                return Command('stop')
            self.next_stage(now, 'out of the slot')
        if self.stage == 'out of the slot':
            if self.driven < self.depth:
                self.phase = f'out of the {slot} slot'
                return self.hold(world, towards_slot, -p.parking_speed)
            self.next_stage(now, 'turn to the exit')
        if self.stage == 'turn to the exit':
            self.phase = 'turn back down the aisle'
            command = self.rotate_to(world, self.aisle + math.pi)
            if command is not None:
                return command
            self.next_stage(now, 'exit')
        if self.stage == 'exit':
            # by the camera: turning on the spot twice makes the odometry heading a few
            # degrees off (wheel slip). Steer by the aisle line in view (either side)
            self.find_bend(world)
            _, d, exit_centre = self.aisle_frame()
            centre = self.centre if self.centre is not None else tuple(exit_centre)
            if not self.centre_near(world) and \
                    (np.array(centre) - np.array(world.pose[:2])) @ d < 0.0:
                fitted = 'fitted' if self.centre is not None else 'expected'
                self.phase = f'exit: back along the aisle ({fitted} corner)'
                view = self.aisle_view(world)
                if view is not None:            # steer parallel to the line, to the centre
                    angle, offset = view
                    w = p.parking_view_angle_gain * angle + p.parking_view_offset_gain * offset
                    return Command('external', v=p.parking_speed, w=max(-0.8, min(0.8, w)))
                return self.along(world, -1.0)
            self.centre = centre
            self.next_stage(now, 'turn out')
        if self.stage == 'turn out':
            if not self.turned(world, self.road):
                self.phase = 'turn onto the road around ({:.2f}, {:.2f})'.format(*self.centre)
                return self.turn_command(world)
        return None


class LevelCrossingMission(Mission):
    """Stop while the level crossing bar is down; pass right after it went up.

    The bar is seen by the camera (level_crossing.py: 'bar_down' / 'bar_up' in the signs). It
    goes down and up periodically (sim: 10 s each), and the robot needs ~5 s from its waiting
    place to be clear of it. So, like the traffic light, the robot passes only when it saw the
    bar go up (a whole up phase is then ahead):
      approach  follow the lane slowly (level_speed). Every sighting of the bar down gives its
                position (odometry: camera + distance along the bearing), so the robot stops
                at the waiting place (level_wait_distance from the camera) even when the bar is
                not detected in the last images. It also stops when the bar is seen down that
                close, or seen up closer than level_pole_distance
      wait      stand still until the bar, seen down before, is seen up (the raised pole), or
                is not seen down for level_up_time while waiting. It must have been seen down
                from closer than level_go_distance: from further away the rest of the up phase
                is too short to pass, and the robot waits for the next cycle (as if the bar was
                up when it came)
      pass      follow the lane at >= level_pass_speed; done level_pass_distance after the bar
                was last seen ahead
    It also passes after level_max_wait, and ends without a bar after level_max_distance.
    """

    name = 'level_crossing'

    def start(self, now, world):
        super().start(now, world)
        self.stage = 'approach'
        self.down_seen = None                   # last time the bar was seen down
        self.up_at = None                       # time it was seen going up
        self.down_distance = None               # m, when it was last seen down
        self.bar_points = []                    # bar positions seen (odom)
        self.last_pose = world.pose
        self.driven = 0.0                       # m since the start / since the bar was seen
        self.waited = None

    def seen(self, now, world, name):
        """Return the distance of a recent near detection of 'bar_down' / 'bar_up', or None.

        0: seen, distance unknown (a raised bar whose top is out of the image: it is near).
        """
        s = world.signs.get(name)
        if s is None or now - s[0] > self.p.level_seen or not 0 <= s[1] <= self.p.level_range:
            return None
        return s[1]

    def camera(self, pose):
        """Camera position (odom) and the heading unit vector."""
        h = np.array([math.cos(pose[2]), math.sin(pose[2])])
        return np.array(pose[:2]) + self.p.level_camera_x * h, h

    def to_bar(self, pose):
        """Distance from the camera to the remembered bar along the heading, or None."""
        if not self.bar_points or pose is None:
            return None
        cam, h = self.camera(pose)
        return float((np.median(np.array(self.bar_points[-10:]), axis=0) - cam) @ h)

    def step(self, now, world):
        p = self.p
        pose = world.pose
        if pose is not None:
            if self.last_pose is not None:
                self.driven += math.hypot(pose[0] - self.last_pose[0],
                                          pose[1] - self.last_pose[1])
            self.last_pose = pose
        down = self.seen(now, world, 'bar_down')
        up = self.seen(now, world, 'bar_up')
        if down is not None:
            self.down_seen = world.signs['bar_down'][0]     # time of that image
            self.down_distance = down
            self.up_at = None
            if pose is not None and down <= p.level_map_range and \
                    abs(world.signs['bar_down'][2]) <= p.level_max_bearing:
                cam, _ = self.camera(pose)
                bearing = pose[2] + world.signs['bar_down'][2]
                self.bar_points.append(cam + down * np.array([math.cos(bearing),
                                                              math.sin(bearing)]))
        elif self.down_seen is not None and self.up_at is None and \
                (up is not None or
                 (self.stage == 'wait' and now - self.down_seen >= p.level_up_time)):
            # it went up: a whole up phase is ahead, but from further away than
            # level_go_distance the robot needs more than that to pass
            if self.down_distance <= p.level_go_distance:
                self.up_at = now
            else:
                self.down_seen = None           # as if it was up when the robot came
        if down is not None or up is not None:
            if self.stage != 'pass':
                self.driven = 0.0               # distance counts from the last sighting
        if self.stage == 'pass':
            if down is not None or up is not None:
                self.driven = 0.0
            if self.driven >= p.level_pass_distance:
                return None
            self.phase = 'pass under the bar'
            return Command('follow', min_speed=p.level_pass_speed)
        if self.up_at is not None or (self.waited is not None and
                                      now - self.waited > p.level_max_wait):
            self.stage, self.driven = 'pass', 0.0
            self.phase = 'the bar went up: pass'
            return Command('follow', min_speed=p.level_pass_speed)
        if self.stage == 'approach':
            remaining = self.to_bar(pose)
            if down is not None and down <= p.level_wait_distance or \
                    up is not None and up <= p.level_pole_distance or \
                    remaining is not None and remaining <= p.level_wait_distance:
                self.stage, self.waited = 'wait', now
            elif self.down_seen is None and up is None and not self.bar_points and \
                    self.driven > p.level_max_distance:
                self.phase = 'no bar seen'
                self.failed = True              # nothing done: not this mission
                return None
            else:
                state = 'down' if down is not None else 'up' if up is not None else 'not seen'
                left = '' if remaining is None else f', {remaining:.2f} m'
                self.phase = f'approach (bar {state}{left})'
                return Command('follow', p.level_speed)
        state = 'down' if down is not None else 'up, wait for the next cycle' \
            if self.down_seen is None else 'not seen'
        self.phase = f'wait (bar {state})'
        return Command('stop')


class TunnelMission(Mission):
    """Cross the tunnel room by lidar and odometry, from the entrance to the known exit.

    No lines inside; three obstacles of unknown position (tunnel.py):
      enter     follow the lane slowly; where the lines end before the entrance, steer to the
                middle of the opening (nearest wall points ahead on both sides), until the
                lidar sees walls closer than tunnel_entrance on both sides: the robot is in the
                entrance opening. The room direction is the line fitted to the long wall on the
                right (else the mean heading on the road). The exit opening is then
                tunnel_exit_forward ahead and tunnel_exit_left to the left of it, facing left
                (odometry from here). Straight on tunnel_into through the opening
      cross     every scan goes into an occupancy grid (odometry); every tunnel_replan s an A*
                path is planned to tunnel_out beyond the exit opening (it keeps clear of walls
                and obstacles, to the middle of free space, and inside the room: ahead of the
                entrance, before the exit wall, tunnel_room_margin on the other sides) and
                followed by pure pursuit;
                larger turns on the spot when nothing is near
      exit      behind the exit opening: normal lane following
    """

    name = 'tunnel'

    def start(self, now, world):
        super().start(now, world)
        self.stage = 'enter'
        self.headings = []
        self.grid = None
        self.path = None
        self.planned = None
        self.last_scan = None
        self.last_pose = None
        self.blind = 0.0                        # m driven without lines before the entrance

    def in_entrance(self, points):
        """Return True if walls are close on both sides, abeam."""
        abeam = points[np.abs(points[:, 0]) < 0.08]
        left = abeam[(abeam[:, 1] > 0.05) & (abeam[:, 1] < self.p.tunnel_entrance)]
        right = abeam[(abeam[:, 1] < -0.05) & (abeam[:, 1] > -self.p.tunnel_entrance)]
        return len(left) > 0 and len(right) > 0

    def room_direction(self, points, pose):
        """Direction (odom yaw) of the room's long wall on the right of the entrance, or None.

        From the entrance the wall on the right runs straight ahead for ~2 m: a line fitted to
        it gives the room direction better than the heading on the road before (a few deg off).
        """
        wall = points[(points[:, 1] < -0.1) & (points[:, 1] > -0.45) &
                      (points[:, 0] > 0.2) & (points[:, 0] < 1.6)]
        if len(wall) < 20:
            return None
        mean = wall.mean(axis=0)
        _, sv, vt = np.linalg.svd(wall - mean, full_matrices=False)
        if sv[1] / math.sqrt(len(wall)) > 0.02:
            return None                         # not one straight wall
        u = vt[0] if vt[0][0] > 0 else -vt[0]
        return pose[2] + math.atan2(u[1], u[0])

    def plan_exit(self, pose, points):
        """Exit opening (odom) from the entrance pose, and the grid around the room."""
        p = self.p
        road = self.room_direction(points, pose)
        if road is None:
            c, s = np.mean(self.headings[-15:], axis=0) if self.headings else \
                (math.cos(pose[2]), math.sin(pose[2]))
            road = math.atan2(s, c)
        d = np.array([math.cos(road), math.sin(road)])
        left = np.array([-d[1], d[0]])
        here = np.array(pose[:2])
        self.exit_dir = left
        self.exit_centre = here + p.tunnel_exit_forward * d + p.tunnel_exit_left * left
        self.goal = self.exit_centre + p.tunnel_out * left
        self.grid = GridPlanner((here + self.exit_centre) / 2, inflate=p.tunnel_inflate,
                                soft=p.tunnel_soft)
        # the path stays in the room (ahead of the entrance, before the exit wall, with a
        # margin) or in the exit opening
        x, y = self.grid.centres()
        f = (x - here[0]) * d[0] + (y - here[1]) * d[1]
        lt = (x - here[0]) * left[0] + (y - here[1]) * left[1]
        m = p.tunnel_room_margin
        room = (f > 0.0) & (f < p.tunnel_exit_forward + m) & (lt > -m) & \
            (lt < p.tunnel_exit_left)
        opening = (np.abs(f - p.tunnel_exit_forward) < 0.2) & (lt >= p.tunnel_exit_left - 0.1) & \
            (lt < p.tunnel_exit_left + p.tunnel_out + 0.1)
        self.grid.allowed = room | opening

    def step(self, now, world):
        p = self.p
        if now - self.started > p.tunnel_max_time:
            self.phase = 'too long'
            return None
        pose, scan = world.pose, world.scan
        if pose is None or scan is None:
            return Command('stop')
        points = scan_points_robot(scan.ranges, scan.angle_min, scan.angle_increment)
        if self.stage == 'enter':
            if not self.in_entrance(points):
                lane = world.lane
                lines = 0 if lane is None else max(len(lane.left), len(lane.right))
                if lines >= p.tunnel_line_points or not self.headings:
                    self.last_pose = None
                    self.headings.append((math.cos(pose[2]), math.sin(pose[2])))
                    self.phase = 'enter: follow the lane to the entrance'
                    return Command('follow', p.tunnel_speed)
                # the lines end before the entrance: to the middle of the opening (the
                # nearest wall points ahead on each side), else straight on along the road;
                # no entrance after tunnel_blind m: not the tunnel (a wrong sign), give up
                if self.last_pose is not None:
                    self.blind += math.hypot(pose[0] - self.last_pose[0],
                                             pose[1] - self.last_pose[1])
                self.last_pose = pose
                if self.blind > p.tunnel_blind:
                    self.phase = 'no entrance found'
                    self.failed = True              # nothing done: not this mission
                    return None
                ahead = points[(points[:, 0] > 0.0) & (points[:, 0] < 0.6) &
                               (np.abs(points[:, 1]) < 0.4)]
                left, right = ahead[ahead[:, 1] > 0], ahead[ahead[:, 1] < 0]
                if len(left) and len(right):
                    a = left[np.argmin(np.linalg.norm(left, axis=1))]
                    b = right[np.argmin(np.linalg.norm(right, axis=1))]
                    error = math.atan2((a[1] + b[1]) / 2, max((a[0] + b[0]) / 2, 0.05))
                    self.phase = 'enter: lines ended, to the middle of the opening'
                else:
                    c, s_ = np.mean(self.headings[-15:], axis=0)
                    error = math.atan2(s_, c) - pose[2]
                    error = math.atan2(math.sin(error), math.cos(error))
                    self.phase = 'enter: lines ended, straight on to the entrance'
                return Command('external', v=p.tunnel_speed, w=max(-1.0, min(1.0, 2.0 * error)))
            self.plan_exit(pose, points)
            self.entrance = np.array(pose[:2])
            self.stage = 'into the room'
        here = np.array(pose[:2])
        if scan is not self.last_scan:
            # at the pose of the scan's time: while turning, the latest pose smears the map
            self.grid.add(to_odom(points, world.scan_pose or pose))
            self.last_scan = scan
        if self.stage == 'into the room':
            # through the opening first: there the walls are too close for the planner
            if np.linalg.norm(here - self.entrance) < p.tunnel_into:
                self.phase = 'into the room'
                return Command('external', v=p.tunnel_speed, w=0.0)
            self.stage = 'cross'
        if (here - self.exit_centre) @ self.exit_dir > p.tunnel_done:
            self.phase = 'out of the tunnel'
            return None                         # behind the exit: lane following
        if self.planned is None or now - self.planned >= p.tunnel_replan or self.path is None:
            path = self.grid.plan(here, self.goal)
            self.planned = now
            if path is not None:
                self.path = path
        if self.path is None:
            self.phase = 'cross: no path'
            return Command('stop')
        target = pursuit_point(self.path, here, p.tunnel_lookahead)
        dx, dy = target - here
        error = math.atan2(dy, dx) - pose[2]
        error = math.atan2(math.sin(error), math.cos(error))
        left = np.linalg.norm(self.goal - here)
        self.phase = f'cross: path to the exit ({left:.2f} m)'
        if abs(error) > p.tunnel_rotate and clearance(points) > p.tunnel_rotate_room:
            return Command('external', v=0.0, w=math.copysign(0.8, error))
        return Command('external', v=p.tunnel_speed, w=max(-1.0, min(1.0, 2.5 * error)))


def implemented(params):
    """Return {mission name: behaviour} of the missions that are implemented."""
    return {'traffic_light': TrafficLightMission(params),
            'intersection': IntersectionMission(params),
            'construction': ConstructionMission(params),
            'parking': ParkingMission(params),
            'level_crossing': LevelCrossingMission(params),
            'tunnel': TunnelMission(params)}
