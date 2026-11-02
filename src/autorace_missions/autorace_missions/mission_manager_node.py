"""T08.1: mission manager node (see manager.py for the logic).

Subscribed: signs (autorace_interfaces/SignArray), traffic_light (TrafficLight), lane (Lane),
            scan (LaserScan), TF odom->base
Published:  control/command      autorace_interfaces/DriveCommand, 10 Hz, to the lane follower
            control/mission_cmd  geometry_msgs/Twist, when a mission drives by itself
            mission/state        std_msgs/String, e.g. 'lane' or 'parking: placeholder: slow'

Switch missions on/off with `missions` (all | none | comma list). The real arena does not
have every mission; set the list in config/missions_real.yaml.
  ros2 run autorace_missions mission_manager --ros-args -p missions:=traffic_light,parking
"""
from dataclasses import fields
import math

from autorace_interfaces.msg import DriveCommand, Lane, SignArray, TrafficLight
from autorace_missions.behaviours import implemented
from autorace_missions.manager import ManagerParams, MissionManager, World
from geometry_msgs.msg import Twist
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros

MODES = {'follow': DriveCommand.FOLLOW, 'stop': DriveCommand.STOP,
         'external': DriveCommand.EXTERNAL}
LINES = {'': DriveCommand.ANY_LINE, 'yellow': DriveCommand.YELLOW_LINE,
         'white': DriveCommand.WHITE_LINE}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MissionManagerNode(Node):

    def __init__(self):
        super().__init__('mission_manager')
        self.declare_parameters('', [
            ('rate', 10.0), ('odom_frame', 'odom'), ('base_frame', 'base_footprint'),
        ] + [(f.name, f.default) for f in fields(ManagerParams)])
        self.p = lambda name: self.get_parameter(name).value
        params = ManagerParams(**{f.name: self.p(f.name) for f in fields(ManagerParams)})
        self.manager = MissionManager(params, implemented(params))
        self.world = World()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(SignArray, 'signs', self.on_signs, 10)
        self.create_subscription(TrafficLight, 'traffic_light', self.on_light, 10)
        self.create_subscription(Lane, 'lane', self.on_lane, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.command_pub = self.create_publisher(DriveCommand, 'control/command', 10)
        self.twist_pub = self.create_publisher(Twist, 'control/mission_cmd', 10)
        self.state_pub = self.create_publisher(String, 'mission/state', 10)
        self.last_state = None
        self.create_timer(1.0 / self.p('rate'), self.on_timer)
        self.get_logger().info(
            f"missions on: {', '.join(self.manager.enabled) or 'none'}")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_signs(self, msg):
        now = self.now()
        for s in msg.signs:
            self.world.signs[s.name] = (now, s.distance, s.bearing)
            self.manager.add_sign(now, s.name, s.distance, s.bearing)

    def on_light(self, msg):
        self.manager.add_light(self.now(), msg.colour, msg.distance, msg.bearing)

    def on_lane(self, msg):
        self.world.lane = msg
        self.world.lane_pose = self.lookup_pose(Time.from_msg(msg.header.stamp))

    def on_scan(self, msg):
        self.world.scan = msg
        self.world.scan_pose = self.lookup_pose(Time.from_msg(msg.header.stamp))

    def lookup_pose(self, stamp=None):
        """(x, y, yaw) of the base in odom at stamp (default: the latest), or None."""
        try:
            tf = self.tf_buffer.lookup_transform(self.p('odom_frame'), self.p('base_frame'),
                                                 stamp or Time(), timeout=Duration(seconds=0.0))
        except tf2_ros.TransformException:
            return None if stamp is None else self.lookup_pose()
        t, q = tf.transform.translation, tf.transform.rotation
        return (t.x, t.y, yaw_of(q))

    def update_pose(self):
        pose = self.lookup_pose()
        if pose is not None:
            self.world.pose = pose

    def on_timer(self):
        self.update_pose()
        now = self.now()
        command = self.manager.step(now, self.world)
        msg = DriveCommand(mode=MODES[command.mode], speed_limit=float(command.speed_limit),
                           min_speed=float(command.min_speed), line=LINES[command.line],
                           source=self.manager.active.name if self.manager.active else 'lane')
        msg.header.stamp = self.get_clock().now().to_msg()
        self.command_pub.publish(msg)
        if command.mode == 'external':
            twist = Twist()
            twist.linear.x, twist.angular.z = float(command.v), float(command.w)
            self.twist_pub.publish(twist)
        state = self.manager.state
        self.state_pub.publish(String(data=state))
        if state != self.last_state:
            self.get_logger().info(f'state: {state}')
            self.last_state = state


def main():
    rclpy.init()
    node = MissionManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
