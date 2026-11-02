"""T06: lane follower: /lane -> pure pursuit -> /cmd_vel (see control.py).

Subscribed: lane (autorace_interfaces/Lane), scan (sensor_msgs/LaserScan), TF odom -> base,
  control/command      autorace_interfaces/DriveCommand from the mission manager (T08.1):
                       FOLLOW with a speed limit / minimum speed / one line only (the centre
                       is then the yellow or white line shifted by half a lane width: the
                       branch of a fork), STOP, or EXTERNAL = drive with
  control/mission_cmd  geometry_msgs/Twist, the mission's own velocity (e.g. around obstacles)
  Without a command for `command_timeout` s the follower is back to plain lane following, so
  it works the same without the mission manager.
Published:
  cmd_vel          geometry_msgs/TwistStamped (stamped:=true, Jazzy sim) or Twist (Humble robot)
  control/target   geometry_msgs/PointStamped   look-ahead point (RViz)
  control/state    std_msgs/String              following / memory / lane lost / obstacle ...
Speed: at most near_speed while the lidar sees an object near ahead (only matters when
v_max is higher, e.g. v_max:=0.22 for fast lane following).
Each detected path is stored in the odom frame. The command is then computed at a fixed
rate from the latest path and the CURRENT robot pose, which also compensates the camera and
detection delay. Stop and resume while running:
  ros2 param set /lane_follower enabled false
"""
from dataclasses import fields
import math

from autorace_interfaces.msg import DriveCommand, Lane
from autorace_lane.control import ControlParams, LaneController, one_line_centre, to_odom
from geometry_msgs.msg import PointStamped, Twist, TwistStamped
import numpy as np
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LaneFollower(Node):

    def __init__(self):
        super().__init__('lane_follower')
        self.declare_parameters('', [
            ('stamped', True), ('rate', 20.0), ('enabled', True),
            ('odom_frame', 'odom'), ('base_frame', 'base_footprint'),
            ('obstacle_stop', True), ('stop_distance', 0.20), ('stop_half_angle_deg', 20.0),
            ('command_timeout', 1.0), ('mission_cmd_timeout', 0.5),
            ('external_stop_distance', 0.10),     # missions drive closer to obstacles
            ('lane_width', 0.22),                 # m, for a centre from one line only
            ('min_line_points', 4),               # one line only: shorter lines are not used
            # objects near ahead (barriers, bar, tunnel walls, robots): drive at most
            # near_speed while the lidar sees something within near_distance in +-near_angle
            ('near_speed', 0.12), ('near_distance', 0.70), ('near_angle_deg', 60.0),
            # real robot: the image stamps come from the robot's clock; if it differs from
            # this PC's clock by more than this (s), the arrival time is used instead
            ('max_clock_skew', 0.5),
        ] + [(f.name, f.default) for f in fields(ControlParams)])
        self.p = lambda name: self.get_parameter(name).value
        self.controller = LaneController(self.control_params())
        self.add_on_set_parameters_callback(self.on_parameters)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.obstacle = math.inf             # closest lidar range ahead (m)
        self.near = math.inf                 # closest lidar range in the wider sector (m)
        self.command = None                  # (DriveCommand, receive time)
        self.mission_cmd = None              # (Twist, receive time)
        self.create_subscription(Lane, 'lane', self.on_lane, 10)
        self.create_subscription(DriveCommand, 'control/command', self.on_command, 10)
        self.create_subscription(Twist, 'control/mission_cmd', self.on_mission_cmd, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        cmd_type = TwistStamped if self.p('stamped') else Twist
        self.cmd_pub = self.create_publisher(cmd_type, 'cmd_vel', 10)
        self.target_pub = self.create_publisher(PointStamped, 'control/target', 10)
        self.state_pub = self.create_publisher(String, 'control/state', 10)
        self.last_time = None
        self.last_state = None
        self.create_timer(1.0 / self.p('rate'), self.on_timer)

    def control_params(self):
        return ControlParams(**{f.name: self.p(f.name) for f in fields(ControlParams)})

    def on_parameters(self, params):
        names = {f.name for f in fields(ControlParams)}
        if any(p.name in names for p in params):
            values = self.controller.p.__dict__.copy()
            values.update({p.name: p.value for p in params if p.name in names})
            self.controller.p = ControlParams(**values)
        return SetParametersResult(successful=True)

    def robot_pose(self, stamp=None):
        """(x, y, yaw) of the base in the odom frame, at stamp (or the latest)."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.p('odom_frame'), self.p('base_frame'), stamp or Time(),
                timeout=Duration(seconds=0.0))
        except tf2_ros.TransformException:
            if stamp is None:
                return None
            return self.robot_pose()          # image older than the TF buffer: use the latest
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, yaw_of(q)

    def centre_path(self, msg):
        """Centre path (N x 2, robot frame) of a Lane message, or None.

        If the mission asks for one line only, the centre is that line shifted by half a lane
        width to the inside (control.one_line_centre). Without that line in the image, the
        remembered path is kept (None).
        """
        now = self.get_clock().now()
        cmd = self.command[0] if self.fresh(self.command, self.p('command_timeout'), now) \
            else None
        one_line = cmd is not None and cmd.mode == DriveCommand.FOLLOW and \
            cmd.line != DriveCommand.ANY_LINE
        if one_line:
            yellow = cmd.line == DriveCommand.YELLOW_LINE
            points = msg.left if yellow else msg.right
            if len(points) < self.p('min_line_points'):
                return None
            line = np.array([[p.x, p.y] for p in points])
            return one_line_centre(line, yellow, self.p('lane_width'))
        if msg.status == Lane.NONE or len(msg.centre) < 2:
            return None
        return np.array([[p.x, p.y] for p in msg.centre])

    def on_lane(self, msg):
        path = self.centre_path(msg)
        if path is None:
            return
        stamp, now = Time.from_msg(msg.header.stamp), self.get_clock().now()
        skew = (now - stamp).nanoseconds * 1e-9
        if abs(skew) > self.p('max_clock_skew'):
            # otherwise every path looks too old (or never ages) to the controller
            self.get_logger().warn(
                f'image stamps are {skew:+.2f} s off this clock (robot and PC clocks not '
                'synchronised?): using the arrival time', throttle_duration_sec=10.0)
            stamp = now
            pose = self.robot_pose()
        else:
            pose = self.robot_pose(stamp)
        if pose is None:
            return
        self.controller.update_path(to_odom(path, pose), msg.confidence,
                                    stamp.nanoseconds * 1e-9, pose)

    def on_command(self, msg):
        self.command = (msg, self.get_clock().now())

    def on_mission_cmd(self, msg):
        self.mission_cmd = (msg, self.get_clock().now())

    def fresh(self, item, timeout, now):
        return item is not None and (now - item[1]).nanoseconds * 1e-9 < timeout

    def on_scan(self, msg):
        ranges = np.asarray(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        angles = (angles + np.pi) % (2 * np.pi) - np.pi
        ahead = np.abs(angles) < math.radians(self.p('stop_half_angle_deg'))
        valid = np.isfinite(ranges) & (ranges > msg.range_min)
        close = ranges[ahead & valid]
        self.obstacle = float(close.min()) if len(close) else math.inf
        wide = ranges[(np.abs(angles) < math.radians(self.p('near_angle_deg'))) & valid]
        self.near = float(wide.min()) if len(wide) else math.inf

    def blocked(self, distance):
        return self.p('obstacle_stop') and self.obstacle < distance

    def on_timer(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        dt = 1.0 / self.p('rate') if self.last_time is None else max(t - self.last_time, 1e-3)
        self.last_time = t
        pose = self.robot_pose()
        cmd = self.command[0] if self.fresh(self.command, self.p('command_timeout'), now) \
            else None
        if pose is None or not self.p('enabled'):
            v, w = 0.0, 0.0
            self.controller.v = self.controller.w = 0.0
            state = 'disabled' if not self.p('enabled') else 'waiting for odom'
        elif cmd is not None and cmd.mode == DriveCommand.STOP:
            v, w = self.controller.smooth(0.0, 0.0, dt)
            state = f'stop ({cmd.source})'
        elif cmd is not None and cmd.mode == DriveCommand.EXTERNAL:
            v_wanted = w_wanted = 0.0
            if self.fresh(self.mission_cmd, self.p('mission_cmd_timeout'), now):
                v_wanted = self.mission_cmd[0].linear.x
                w_wanted = self.mission_cmd[0].angular.z
            state = f'external ({cmd.source})'
            if v_wanted > 0 and self.blocked(self.p('external_stop_distance')):
                v_wanted, state = 0.0, f'obstacle ({cmd.source})'
            v, w = self.controller.smooth(v_wanted, w_wanted, dt)
        else:
            limit = cmd.speed_limit if cmd is not None and cmd.speed_limit > 0 else None
            floor = cmd.min_speed if cmd is not None else 0.0
            if self.near < self.p('near_distance') and self.p('near_speed') < self.p('v_max'):
                limit = min(limit or math.inf, self.p('near_speed'))   # objects near: slower
            v, w = self.controller.command(pose, t, dt, self.blocked(self.p('stop_distance')),
                                           limit, floor)
            state = self.controller.state
            if cmd is not None and cmd.line != DriveCommand.ANY_LINE:
                state += ' on the yellow line' if cmd.line == DriveCommand.YELLOW_LINE \
                    else ' on the white line'
            if limit is not None:
                source = cmd.source if cmd is not None and cmd.speed_limit > 0 and \
                    cmd.speed_limit <= limit else 'objects near'
                state += f' (limit {limit:.2f}, {source})'
            elif floor > 0:
                state += f' (at least {floor:.2f}, {cmd.source})'
        self.publish_cmd(v, w, now)
        if state != self.last_state:
            self.get_logger().info(f'state: {state}')
            self.last_state = state
        self.state_pub.publish(String(data=state))
        if self.controller.target is not None:
            target = PointStamped()
            target.header.stamp = now.to_msg()
            target.header.frame_id = self.p('base_frame')
            target.point.x, target.point.y = map(float, self.controller.target)
            self.target_pub.publish(target)

    def publish_cmd(self, v, w, now):
        if self.p('stamped'):
            msg = TwistStamped()
            msg.header.stamp = now.to_msg()
            msg.header.frame_id = self.p('base_frame')
            twist = msg.twist
        else:
            msg = twist = Twist()
        twist.linear.x, twist.angular.z = float(v), float(w)
        self.cmd_pub.publish(msg)


def main():
    rclpy.init()
    node = LaneFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_cmd(0.0, 0.0, node.get_clock().now())   # stop the robot
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
