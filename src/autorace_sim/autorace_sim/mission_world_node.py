"""T08.0: mission world referee for Gazebo Harmonic (sim only, not on the real robot).

Does the job of the ROBOTIS Gazebo Classic plugins, and judges the run:
  traffic light   red 5 s -> yellow 1 s -> green 5 s (only the lit lamp model is shown)
  level crossing  bar down / up every 10 s (set_pose, same as the ROBOTIS plugin)
Both are moved with the gz service /world/<world>/set_pose_vector, on sim time.

From the TRUE robot pose (/ground_truth/pose) it publishes events on /mission_world/events
(std_msgs/String, JSON), which lane_monitor writes into its summary:
  zone_enter / zone_exit   the robot enters or leaves the area of a mission (time spent)
  light_passed             the robot front crossed the traffic-light stop line, with the
                           colour; violation = red
  contact                  the robot footprint touches a mission object (sign, light, bar,
                           barrier, tunnel wall, parked robot); min clearance is also kept
  stopped                  the robot stood still for 2 s in the parking zone (moved less than
                           2 cm and turned less than 0.05 rad: the simulated burger creeps
                           ~0.5 cm/s after a stop; turning on the spot is not a stop):
                           which slot, fully inside the lines or not
  branch                   the robot drove into a branch of the intersection: which one, and
                           whether it is the one of the arrow
The current state (light colour, bar, arrow, occupied slot) is on /mission_world/state.

  ros2 run autorace_sim mission_world --ros-args -p missions:=all -p world_file:=<sdf>
(started by autorace_sim.launch.py when at least one mission is on)
"""
import json
import math
import random
import subprocess

from autorace_sim.missions import (BAR_DOWN, BAR_PERIOD, BAR_UP, BRANCHES, crossed_gate,
                                   in_rect, LIGHT_GATE, LIGHT_HIDDEN_Z, LIGHT_PHASES,
                                   model_footprint, object_footprints, OBJECTS, parked_in,
                                   PARKING_SLOTS, parse_missions, polygon_distance, ROBOT_FRONT,
                                   robot_polygon, ZONES)
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def light_colour(t, offset):
    """Colour of the traffic light at sim time t (s)."""
    cycle = sum(d for _, d in LIGHT_PHASES)
    s = (t + offset) % cycle
    for colour, duration in LIGHT_PHASES:
        if s < duration:
            return colour
        s -= duration
    return LIGHT_PHASES[-1][0]


def bar_down(t, offset):
    return int((t + offset) // BAR_PERIOD) % 2 == 0


class GzPoses:
    """Move models with the gz service set_pose_vector, in the background.

    The `gz service` command is used: the gz-transport Python bindings replace the SIGINT
    handler, and the node then cannot be stopped with Ctrl-C.
    """

    def __init__(self, world):
        self.service = f'/world/{world}/set_pose_vector'
        self.proc = None
        self.pending = None

    def busy(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self, poses):
        """Start moving: poses = {model name: (x, y, z, roll, pitch, yaw)}."""
        items = []
        for name, (x, y, z, r, p, yw) in poses.items():
            cr, sr = math.cos(r / 2), math.sin(r / 2)
            cp, sp = math.cos(p / 2), math.sin(p / 2)
            cy, sy = math.cos(yw / 2), math.sin(yw / 2)
            q = (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                 cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)
            items.append(f'pose: {{name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
                         f'orientation: {{w: {q[0]}, x: {q[1]}, y: {q[2]}, z: {q[3]}}}}}')
        self.proc = subprocess.Popen(
            ['gz', 'service', '-s', self.service, '--reqtype', 'gz.msgs.Pose_V',
             '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', ' '.join(items)],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)

    def succeeded(self):
        """After the call finished: True if Gazebo accepted it."""
        out = self.proc.communicate()[0]
        self.proc = None
        return 'data: true' in out


class MissionWorld(Node):

    def __init__(self):
        super().__init__('mission_world', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameters('', [
            ('missions', 'all'), ('world_file', ''), ('models_dir', ''), ('world', 'default'),
            ('arrow', 'right'), ('parked_slot', 'left'),
            ('light_offset', -1.0), ('bar_offset', -1.0),     # s; < 0: random phase
            ('stop_time', 2.0), ('rate', 20.0),
        ])
        self.p = lambda name: self.get_parameter(name).value
        self.missions = parse_missions(self.p('missions'))
        cycle = sum(d for _, d in LIGHT_PHASES)
        self.light_offset = self.p('light_offset')
        if self.light_offset < 0:
            self.light_offset = random.uniform(0, cycle)
        self.bar_offset = self.p('bar_offset')
        if self.bar_offset < 0:
            self.bar_offset = random.uniform(0, 2 * BAR_PERIOD)

        names = [n for m in self.missions for n in OBJECTS[m] if n != 'traffic_bar']
        if 'traffic_light' in self.missions:
            names += ['traffic_light_red']
        if 'parking' in self.missions:
            names += ['parked_robot']
        if 'intersection' in self.missions and self.p('arrow') == 'left':
            names = ['traffic_left' if n == 'traffic_right' else n for n in names]
        with open(self.p('world_file')) as f:
            self.objects = object_footprints(f.read(), self.p('models_dir'), names)
        if 'traffic_light_red' in self.objects:
            self.objects['traffic_light'] = self.objects.pop('traffic_light_red')
        self.bar = {}
        if 'level_crossing' in self.missions:
            for state, pose in (('down', BAR_DOWN), ('up', BAR_UP)):
                self.bar[state] = model_footprint(self.p('models_dir'), 'traffic_bar', pose)

        self.gz = GzPoses(self.p('world')) if ('traffic_light' in self.missions or
                                               'level_crossing' in self.missions) else None
        self.applied = {}                   # what the world shows now: {'light': .., 'bar': ..}
        self.events_pub = self.create_publisher(String, 'mission_world/events', 50)
        self.state_pub = self.create_publisher(String, 'mission_world/state', 10)
        self.create_subscription(PoseStamped, '/ground_truth/pose', self.on_pose, 10)
        self.last = None                    # previous (t, x, y, yaw)
        self.zone = None
        self.zone_since = None
        self.branch = None
        self.touching = set()
        self.clearance = {}
        self.still_since = None
        self.still_at = None
        self.stop_reported = False
        self.last_state_time = -1.0
        self.create_timer(1.0 / self.p('rate'), self.on_timer)
        self.get_logger().info(
            f"missions: {', '.join(self.missions) or 'none'}; arrow {self.p('arrow')}, "
            f"parked robot in the {self.p('parked_slot')} slot; light offset "
            f'{self.light_offset:.1f} s, bar offset {self.bar_offset:.1f} s')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def schedule(self, t):
        """Return what the light and the bar should show at sim time t."""
        s = {}
        if 'traffic_light' in self.missions:
            s['light'] = light_colour(t, self.light_offset)
        if 'level_crossing' in self.missions:
            s['bar'] = 'down' if bar_down(t, self.bar_offset) else 'up'
        return s

    def state(self):
        """Return what the world shows now (a gz call takes ~0.3 s) and the fixed choices."""
        s = {'missions': list(self.missions), **self.applied, 'zone': self.zone}
        if 'intersection' in self.missions:
            s['arrow'] = self.p('arrow')
        if 'parking' in self.missions:
            s['parked_slot'] = self.p('parked_slot')
        s['min_clearance_cm'] = self.report()
        return s

    def on_timer(self):
        t = self.now()
        if t <= 0.0:
            return
        wanted = self.schedule(t)
        if self.gz is not None and self.gz.pending is not None and not self.gz.busy():
            done = self.gz.pending
            self.gz.pending = None
            if self.gz.succeeded():
                changed = {k: v for k, v in done.items() if self.applied.get(k) != v}
                self.applied = done
                self.state_pub.publish(String(data=json.dumps(self.state())))
                self.get_logger().info(f'world: {changed}')
        if wanted != self.applied and self.gz is not None and not self.gz.busy():
            poses = {}
            if 'light' in wanted:
                x, y = self.objects['traffic_light'][0].mean(axis=0)
                for colour, _ in LIGHT_PHASES:
                    z = 0.13 if colour == wanted['light'] else LIGHT_HIDDEN_Z
                    poses[f'traffic_light_{colour}'] = (float(x), float(y), z, 0.0, 0.0, -1.57)
            if 'bar' in wanted:
                poses['traffic_bar'] = BAR_DOWN if wanted['bar'] == 'down' else BAR_UP
            self.gz.start(poses)
            self.gz.pending = wanted
        if t - self.last_state_time >= 1.0:
            self.state_pub.publish(String(data=json.dumps(self.state())))
            self.last_state_time = t

    def event(self, t, name, **data):
        msg = {'t': round(t, 2), 'event': name, **data}
        self.events_pub.publish(String(data=json.dumps(msg)))
        self.get_logger().info(f'event: {msg}')

    def on_pose(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        x, y = msg.pose.position.x, msg.pose.position.y
        yaw = yaw_of(msg.pose.orientation)
        robot = robot_polygon(x, y, yaw)
        s = self.state()
        zone = next((m for m in self.missions if in_rect(x, y, ZONES[m])), None)
        if zone != self.zone:
            if self.zone is not None:
                self.event(t, 'zone_exit', mission=self.zone,
                           duration=round(t - self.zone_since, 2))
            if zone is not None:
                self.event(t, 'zone_enter', mission=zone)
            self.zone, self.zone_since = zone, t
        if 'intersection' in self.missions:
            branch = next((b for b, r in BRANCHES.items() if in_rect(x, y, r)), None)
            if branch is not None and branch != self.branch:
                self.event(t, 'branch', branch=branch, correct=branch == self.p('arrow'))
            self.branch = branch or self.branch

        objects = dict(self.objects)
        if self.bar and 'bar' in s:
            objects['traffic_bar'] = self.bar[s['bar']]
        for name, polys in objects.items():
            d = min(polygon_distance(robot, p) for p in polys) if polys else math.inf
            self.clearance[name] = min(self.clearance.get(name, math.inf), d)
            if d <= 0.0 and name not in self.touching:
                self.touching.add(name)
                extra = {'bar': s['bar']} if name == 'traffic_bar' else {}
                self.event(t, 'contact', object=name, **extra)
            elif d > 0.005:
                self.touching.discard(name)

        if self.last is not None:
            _, x0, y0, yaw0 = self.last
            front0 = (x0 + ROBOT_FRONT * math.cos(yaw0), y0 + ROBOT_FRONT * math.sin(yaw0))
            front1 = (x + ROBOT_FRONT * math.cos(yaw), y + ROBOT_FRONT * math.sin(yaw))
            if 'light' in s and crossed_gate(front0, front1, LIGHT_GATE):
                self.event(t, 'light_passed', colour=s['light'],
                           violation=s['light'] == 'red')

        if self.still_at is None or \
                math.hypot(x - self.still_at[0], y - self.still_at[1]) > 0.02 or \
                abs(math.atan2(math.sin(yaw - self.still_at[2]),
                               math.cos(yaw - self.still_at[2]))) > 0.05:
            self.still_at, self.still_since, self.stop_reported = (x, y, yaw), t, False
        elif (not self.stop_reported and t - self.still_since > self.p('stop_time')
              and 'parking' in self.missions and in_rect(x, y, ZONES['parking'])):
            slot = next((k for k in PARKING_SLOTS if parked_in(robot, k)), None)
            touched = next((k for k, (xs, ys) in PARKING_SLOTS.items()
                            if xs[0] <= x <= xs[1] and ys[0] <= y <= ys[1]), None)
            self.event(t, 'stopped', zone='parking', slot=slot or touched,
                       fully_inside=slot is not None,
                       free_slot=(slot or touched) not in (None, self.p('parked_slot')))
            self.stop_reported = True
        self.last = (t, x, y, yaw)

    def report(self):
        return {name: round(100 * d, 1) for name, d in sorted(self.clearance.items())}


def main():
    rclpy.init()
    node = MissionWorld()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
        # Ctrl-C in a launch terminal sends SIGINT twice (terminal + launch): the second one
        # can hit the executor after shutdown. Nothing is lost, the run is over.
    finally:
        if node.clearance:
            print(json.dumps({'min_clearance_cm': node.report()}), flush=True)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
