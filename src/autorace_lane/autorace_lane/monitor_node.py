"""Closed-loop evaluation in simulation (T06/T07): does the robot stay in its lane.

Uses the TRUE robot pose (/ground_truth/pose, sim only) and the track ground truth
(track_truth.py). The robot itself never sees these. Measured:
  line crossings     the robot centre goes over a painted yellow or white line (main metric)
  line clearance     closest distance between the robot centre and a painted line
  cross-track error  signed distance robot -> true lane centre (RMS, max, % over 3 cm);
                     near junctions the true centreline is ambiguous, so this can flag
                     'departures' that are not real: line crossings are measured directly
  distance           metres driven along the track, mean speed
  missions (T08)     if the mission_world referee runs: its events (zone times, traffic-light
                     passes and red-light violations, contacts with mission objects, parking
                     stops) and the closest distance to each mission object
The run ends after `duration` s, or when the robot has not moved for `stall_time` s (stopped
by an obstacle, end of the lane, or lost). Then a CSV of the trajectory, a summary JSON and a
plot of the path on the track are written.

  ros2 run autorace_lane lane_monitor --ros-args -p duration:=120.0 -p label:=run1
"""
import csv
import json
import math
import os

from ament_index_python.packages import get_package_share_directory
from autorace_lane.track_truth import TrackTruth
import cv2
from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Monitor(Node):

    def __init__(self):
        super().__init__('lane_monitor', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        texture = os.path.join(get_package_share_directory('autorace_sim'), 'models',
                               'turtlebot3_autorace_2020', 'course', 'materials', 'textures',
                               'course.png')
        self.declare_parameters('', [
            ('duration', 120.0), ('stall_time', 6.0), ('lane_half_width', 0.11),
            ('output', '~/autorace_ws/results/closed_loop'), ('label', 'run'),
            ('texture', texture), ('video', False), ('video_fps', 10.0),
        ])
        self.p = lambda name: self.get_parameter(name).value
        self.truth = TrackTruth(self.p('texture'))
        self.rows = []
        self.start = None
        self.last_move = None
        self.done = False
        self.create_subscription(PoseStamped, '/ground_truth/pose', self.on_pose, 10)
        self.events = []
        self.world_state = {}
        self.create_subscription(String, '/mission_world/events', self.on_event, 50)
        self.create_subscription(String, '/mission_world/state', self.on_state, 10)
        self.writer = None
        if self.p('video'):
            from cv_bridge import CvBridge
            from sensor_msgs.msg import Image
            self.bridge = CvBridge()
            self.next_frame = 0.0
            self.create_subscription(Image, '/lane/debug', self.on_debug, 1)

    def on_debug(self, msg):
        """Record the detector debug view (sim time, video_fps frames per second)."""
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.done or self.start is None or t < self.next_frame:
            return
        self.next_frame = t + 1.0 / self.p('video_fps')
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        if self.writer is None:
            out = os.path.expanduser(self.p('output'))
            os.makedirs(out, exist_ok=True)
            self.writer = cv2.VideoWriter(os.path.join(out, self.p('label') + '_debug.mp4'),
                                          cv2.VideoWriter_fourcc(*'mp4v'), self.p('video_fps'),
                                          (frame.shape[1], frame.shape[0]))
        cv2.putText(frame, f't = {t - self.start:5.1f} s', (frame.shape[1] - 110, 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        self.writer.write(frame)

    def on_event(self, msg):
        if not self.done and self.start is not None:
            event = json.loads(msg.data)
            if self.rows:
                event['x'], event['y'] = self.rows[-1]['x'], self.rows[-1]['y']
            self.events.append(event)

    def on_state(self, msg):
        state = json.loads(msg.data)
        if not self.world_state and state.get('zone') and self.start is not None:
            self.events.append({'t': None, 'event': 'zone_enter', 'mission': state['zone']})
        self.world_state = state

    def mission_summary(self):
        """Mission results from the referee events (None without the referee)."""
        if not self.world_state:
            return None
        ev = self.events
        zones = {}
        for e in ev:
            if e['event'] == 'zone_exit':
                zones[e['mission']] = round(zones.get(e['mission'], 0.0) + e['duration'], 1)
        return {
            'missions': self.world_state.get('missions'),
            'arrow': self.world_state.get('arrow'),
            'parked_slot': self.world_state.get('parked_slot'),
            'zone_time_s': zones,
            'zones_entered': [e['mission'] for e in ev if e['event'] == 'zone_enter'],
            'light_passes': [e['colour'] for e in ev if e['event'] == 'light_passed'],
            'red_light_violations': sum(e['event'] == 'light_passed' and e['violation']
                                        for e in ev),
            'contacts': [e['object'] for e in ev if e['event'] == 'contact'],
            'parking_stops': [{k: e[k] for k in ('slot', 'fully_inside', 'free_slot')}
                              for e in ev if e['event'] == 'stopped'],
            'branches': [e['branch'] for e in ev if e['event'] == 'branch'],
            'wrong_branches': sum(e['event'] == 'branch' and not e['correct'] for e in ev),
            'min_clearance_cm': self.world_state.get('min_clearance_cm'),
        }

    def on_pose(self, msg):
        if self.done:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        x, y = msg.pose.position.x, msg.pose.position.y
        yaw = yaw_of(msg.pose.orientation)
        if self.start is None:
            self.start = self.last_move = t
            self.anchor = (x, y)
            self.get_logger().info('recording')
        if math.hypot(x - self.anchor[0], y - self.anchor[1]) > 0.02:   # moved 2 cm
            self.last_move, self.anchor = t, (x, y)
        truth = self.truth.lane_at(x, y, yaw, max_distance=0.3)
        self.rows.append({'t': t, 'x': x, 'y': y, 'yaw': yaw,
                          'error': float('nan') if truth is None else -truth[0],
                          'heading_error': float('nan') if truth is None else truth[1]})
        if t - self.start > self.p('duration') or t - self.last_move > self.p('stall_time'):
            self.done = True

    def summary(self):
        r = self.rows
        xy = np.array([[q['x'], q['y']] for q in r])
        distance = float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1))) if len(r) > 1 \
            else 0.0
        duration = r[-1]['t'] - r[0]['t'] if len(r) > 1 else 0.0
        e = np.array([q['error'] for q in r])
        known = np.isfinite(e)
        e = e[known]
        out = abs(e) > self.p('lane_half_width')
        departures = int(np.sum(np.diff(out.astype(int)) == 1) + (out[0] if len(out) else 0))
        moving = duration - (r[-1]['t'] - self.last_move if r else 0.0)
        line_d = np.minimum(self.truth.line_distance('yellow', xy),
                            self.truth.line_distance('white', xy))
        on_line = line_d < 0.005
        crossings = int(np.sum(np.diff(on_line.astype(int)) == 1) + on_line[0])
        return {
            'label': self.p('label'),
            'duration_s': round(duration, 1),
            'distance_m': round(distance, 2),
            'mean_speed_mps': round(distance / max(moving, 1e-6), 3),
            'ended_by': 'stall' if r and r[-1]['t'] - self.last_move > self.p('stall_time')
            else 'duration',
            'cross_track_rms_cm': round(100 * float(np.sqrt(np.mean(e ** 2))), 2) if len(e)
            else None,
            'cross_track_max_cm': round(100 * float(np.max(np.abs(e))), 2) if len(e) else None,
            'time_over_3cm_pct': round(100 * float(np.mean(np.abs(e) > 0.03)), 1) if len(e)
            else None,
            'line_crossings': crossings,
            'min_line_clearance_cm': round(100 * float(line_d.min()), 1),
            'lane_departures_by_centreline': departures,
            'pose_without_truth_pct': round(100 * (1 - float(np.mean(known))), 1),
            'missions': self.mission_summary(),
        }

    def save(self):
        out = os.path.expanduser(self.p('output'))
        os.makedirs(out, exist_ok=True)
        label = self.p('label')
        with open(os.path.join(out, label + '.csv'), 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(self.rows[0]))
            writer.writeheader()
            writer.writerows(self.rows)
        summary = self.summary()
        with open(os.path.join(out, label + '_summary.json'), 'w') as f:
            json.dump(summary, f, indent=2)
        if self.events:
            with open(os.path.join(out, label + '_events.json'), 'w') as f:
                json.dump(self.events, f, indent=1)
        cv2.imwrite(os.path.join(out, label + '_path.png'), self.plot(summary))
        return summary

    def plot(self, summary):
        """Trajectory on the track texture, coloured by cross-track error (green -> red)."""
        img = cv2.imread(self.p('texture'))
        img = cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        img = (img * 0.6).astype(np.uint8)
        for a, b in zip(self.rows[:-1], self.rows[1:]):
            ua, va = self.truth.to_texture(a['x'], a['y'])
            ub, vb = self.truth.to_texture(b['x'], b['y'])
            e = abs(b['error']) if math.isfinite(b['error']) else 0.0
            level = min(e / self.p('lane_half_width'), 1.0)
            colour = (0, int(255 * (1 - level)), int(255 * level))
            cv2.line(img, (int(2 * ua), int(2 * va)), (int(2 * ub), int(2 * vb)), colour, 3)
        u, v = self.truth.to_texture(self.rows[0]['x'], self.rows[0]['y'])
        cv2.circle(img, (int(2 * u), int(2 * v)), 7, (255, 200, 0), -1)
        for e in self.events:            # mission failures: contacts and red-light violations
            if 'x' in e and (e['event'] == 'contact' or e.get('violation')):
                u, v = self.truth.to_texture(e['x'], e['y'])
                cv2.drawMarker(img, (int(2 * u), int(2 * v)), (0, 0, 255), cv2.MARKER_TILTED_CROSS,
                               16, 3)
                cv2.putText(img, e.get('object', 'red light'), (int(2 * u) + 10, int(2 * v)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1, cv2.LINE_AA)
        text = (f"{summary['label']}: {summary['distance_m']} m in {summary['duration_s']} s, "
                f"RMS {summary['cross_track_rms_cm']} cm, line crossings "
                f"{summary['line_crossings']}, min clearance "
                f"{summary['min_line_clearance_cm']} cm")
        cv2.putText(img, text, (10, img.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1, cv2.LINE_AA)
        return img


def main():
    rclpy.init()
    node = Monitor()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.writer is not None:
            node.writer.release()
        if node.rows:
            print(json.dumps(node.save(), indent=2))
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
