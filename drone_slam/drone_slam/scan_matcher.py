"""
Find the drone on SLAM's map about ten times a second.

In:   scan_flying (sensor_msgs/LaserScan), map (nav_msgs/OccupancyGrid), odom, and the
      map -> odom transform
Out:  slam_pose (geometry_msgs/PoseStamped): x, y and heading on the map, no height

slam_toolbox builds the map, but only gives a position now and then. PX4 needs one all the
time, so this fits each scan onto that map. The maths is in matching.py.
"""
from collections import deque
import math

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from drone_slam.matching import match, WallDistance


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def combine(a, b):
    """Follow pose a, then pose b as seen from there."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])


def reverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])


class ScanMatcher(Node):

    def __init__(self):
        super().__init__('scan_matcher')
        self.period = 1.0 / self.declare_parameter('rate', 10.0).value
        self.min_score = self.declare_parameter('min_score', 0.6).value
        self.max_range = self.declare_parameter('max_range', 12.0).value
        self.use_every = self.declare_parameter('use_every', 4).value
        self.walls = None
        self.odom = deque(maxlen=50)    # time and pose: just over a second
        self.last = None                # time, pose on the map and odometry of the last match
        self.last_try = -1e9
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(PoseStamped, 'slam_pose', 10)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(LaserScan, 'scan_flying', self.on_scan, qos_profile_sensor_data)

    def on_map(self, msg):
        grid = np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
        origin = msg.info.origin.position
        walls = WallDistance(grid, msg.info.resolution, origin.x, origin.y)
        self.walls = walls if walls.usable else None

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom.append((seconds(msg.header.stamp),
                          np.array([p.position.x, p.position.y, yaw_of(p.orientation)])))

    def guess(self, time, odom):
        """Start from the last match plus the odometry since. Without one, ask SLAM."""
        if self.last is not None and 0.0 < time - self.last[0] < 1.0:
            return combine(self.last[1], combine(reverse(self.last[2]), odom))
        try:
            tf = self.tf.lookup_transform('map', 'odom', Time()).transform
        except TransformException:
            return None
        return combine((tf.translation.x, tf.translation.y, yaw_of(tf.rotation)), odom)

    def on_scan(self, msg):
        time = seconds(msg.header.stamp)
        if self.walls is None or not self.odom or time - self.last_try < self.period - 0.005:
            return
        self.last_try = time
        odom = min(self.odom, key=lambda entry: abs(entry[0] - time))[1]
        guess = self.guess(time, odom)
        if guess is None:
            return
        # The lidar sits right above the drone's centre, so no offset is needed.
        r = np.array(msg.ranges[::self.use_every])
        angle = msg.angle_min + np.arange(len(r)) * msg.angle_increment * self.use_every
        hit = (r > msg.range_min) & (r < min(msg.range_max, self.max_range))
        points = np.column_stack([r * np.cos(angle), r * np.sin(angle)])[hit]
        pose, score = match(points, self.walls, guess)
        if pose is None or score < self.min_score:
            self.get_logger().warn(f'Cannot place this scan on the map (score {score:.2f}).',
                                   throttle_duration_sec=2.0)
            return
        self.last = (time, pose, odom)
        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'map'
        out.pose.position.x, out.pose.position.y = float(pose[0]), float(pose[1])
        out.pose.orientation.z = math.sin(pose[2] / 2)
        out.pose.orientation.w = math.cos(pose[2] / 2)
        self.pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(ScanMatcher())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
