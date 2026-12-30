"""
Find the drone on SLAM's map about ten times a second.

In:   scan_flying (sensor_msgs/LaserScan) and odom (nav_msgs/Odometry)
      floors (drone_msgs/Floors), for the map of the floor the drone is on
Out:  slam_pose (geometry_msgs/PoseStamped): x, y and heading on the map, no height
      the map -> odom transform: how far PX4's position is off

slam_toolbox builds the map, but only gives a position now and then, and none at all while the
drone is too high to map. PX4 needs one all the time, so this fits each scan onto that map. The
maths is in matching.py.

map -> odom starts at zero, because SLAM starts its map where PX4 says the drone is. If the scans
stop fitting the map, it is no longer sent. Then everything that flies the drone stops too.

On the stairs neither floor's map fits. Halfway up, the lidar only sees the edge of the next floor,
and fitting that onto a map once moved the position by over 1 m. So between floors, and on a new
floor until its map is there, each scan is fitted onto the last few scans instead. When everything
in view changes at once, the odometry bridges that one moment. Errors add up this way, but only for
the length of the stairs, and the map of the next floor ends that.

Between scans the drone is followed by PX4's speed, never by its position. When PX4 jumps to a new
position, that would look like real movement, and one wrong match would push the next one further.
A match that is further away than the drone can have flown is not used either. If that happens on a
floor's map, the last few scans are tried instead: near the ceiling, the lidar sees the next floor.
"""
from collections import deque
import math

from drone_msgs.msg import Floors
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from drone_slam.matching import match, place, RecentScans, WallDistance

TOO_OLD = 1.0       # s without a match before the position counts as lost
BRIDGE = 0.5        # s that the odometry may bridge when everything in view changes
MAP_JUMP = 0.08     # m that a match on a map may differ from what the speed says, plus MAP_DRIFT
MAP_DRIFT = 0.05    # m for each second since the last match on a map
SCAN_JUMP = 0.03    # m, the same for a match on the last few scans, plus SPEED_OFF
SPEED_OFF = 0.3     # m for each second since the last match: PX4's speed may be off
KEEP_EVERY = 0.3    # s between the scans that are kept while on a floor's map
CHANGING = 0.8      # share of points that fit. Below this the view is changing: keep the scan


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def flat_speed(q, v):
    """Turn a speed seen from the tilted drone into forward and left, both level."""
    # The drone's forward axis, seen from above, points along its heading.
    x = (1 - 2 * (q.y * q.y + q.z * q.z)) * v.x + 2 * (q.x * q.y - q.w * q.z) * v.y \
        + 2 * (q.x * q.z + q.w * q.y) * v.z
    y = 2 * (q.x * q.y + q.w * q.z) * v.x + (1 - 2 * (q.x * q.x + q.z * q.z)) * v.y \
        + 2 * (q.y * q.z - q.w * q.x) * v.z
    c, s = math.cos(yaw_of(q)), math.sin(yaw_of(q))
    return c * x + s * y, c * y - s * x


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
        self.walls = None               # of the floor's map. None on the stairs
        self.shown = None               # which map that is: floor and time
        self.recent = RecentScans()
        self.kept = -1e9                # when a scan was last added to those
        # Time, PX4's pose, and the pose when only its speed is added up: just over a second.
        self.odom = deque(maxlen=50)
        self.last = None                # time, pose on the map and added-up pose of the last match
        self.last_try = -1e9
        self.on_map = -1e9              # when a scan last fitted a floor's map
        self.correction = np.zeros(3)   # map -> odom: x, y and heading
        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(PoseStamped, 'slam_pose', 10)
        self.create_subscription(Floors, 'floors', self.on_floors, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(LaserScan, 'scan_flying', self.on_scan, qos_profile_sensor_data)

    def on_floors(self, msg):
        found = msg.maps[msg.number - 1]
        if msg.between or not found.info.width:
            self.walls = self.shown = None
            return
        shown = msg.number, seconds(found.header.stamp)
        if shown == self.shown:
            return
        self.shown = shown
        grid = np.array(found.data, np.int8).reshape(found.info.height, found.info.width)
        origin = found.info.origin.position
        walls = WallDistance(grid, found.info.resolution, origin.x, origin.y)
        self.walls = walls if walls.usable else None

    def on_odom(self, msg):
        p = msg.pose.pose
        time = seconds(msg.header.stamp)
        pose = np.array([p.position.x, p.position.y, yaw_of(p.orientation)])
        track = np.zeros(3)
        if self.odom:
            before, _, track = self.odom[-1]
            v, step = msg.twist.twist, time - before
            if step <= 0.0:
                return
            track = combine(track, np.array(
                [*flat_speed(p.orientation, v.linear), v.angular.z]) * step)
        self.odom.append((time, pose, track))
        if self.last is None or time - self.last[0] < TOO_OLD:
            self.send_correction(msg.header.stamp)

    def send_correction(self, stamp):
        x, y, yaw = self.correction
        tf = TransformStamped(child_frame_id='odom')
        tf.header.stamp = stamp
        tf.header.frame_id = 'map'
        tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf.sendTransform(tf)

    def guess(self, time, odom, track):
        """
        Return where the drone should be, and if that is certain enough to check a match with.

        That is the last match plus the movement since, or else PX4's position.
        """
        if self.last is not None and 0.0 < time - self.last[0] < TOO_OLD:
            return combine(self.last[1], combine(reverse(self.last[2]), track)), True
        return combine(self.correction, odom), False

    def fit(self, points, walls, guess, most):
        """Match a scan. The pose is None if it fits badly, or moves further than most."""
        pose, score = match(points, walls, guess)
        if (pose is not None
                and (score < self.min_score or math.dist(pose[:2], guess[:2]) > most)):
            pose = None
        return pose, score

    def on_scan(self, msg):
        time = seconds(msg.header.stamp)
        if not self.odom or time - self.last_try < self.period - 0.005:
            return
        if self.walls is None and self.recent.map() is None:
            return                  # just after takeoff: SLAM has not made a map yet
        self.last_try = time
        _, odom, track = min(self.odom, key=lambda entry: abs(entry[0] - time))
        guess, certain = self.guess(time, odom, track)
        # The lidar sits right above the drone's centre, so no offset is needed.
        r = np.array(msg.ranges)
        angle = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        hit = (r > msg.range_min) & (r < min(msg.range_max, self.max_range))
        every = np.column_stack([r * np.cos(angle), r * np.sin(angle)])
        points = every[::self.use_every][hit[::self.use_every]]
        every = every[hit]
        pose, score, on_map = None, 0.0, False
        if self.walls is not None:
            most = MAP_JUMP + MAP_DRIFT * (time - self.on_map) if certain else math.inf
            pose, score = self.fit(points, self.walls, guess, most)
            on_map = pose is not None
        if pose is None and self.last is not None and self.recent.map() is not None:
            most = SCAN_JUMP + SPEED_OFF * (time - self.last[0])
            pose, score = self.fit(points, self.recent.map(), guess, most)
        if pose is None:
            if (self.walls is None and self.last is not None and time - self.last[0] < BRIDGE
                    and len(points)):
                self.recent.restart(place(every, guess))    # the next scan has to fit this one
                return
            self.get_logger().warn(f'Cannot place this scan on the map (score {score:.2f}).',
                                   throttle_duration_sec=2.0)
            return
        # On the stairs, only keep a scan if it shows something new. Each one kept adds its error.
        if (time - self.kept > KEEP_EVERY) if on_map else score < CHANGING:
            self.recent.add(place(every, pose))
            self.kept = time
        if on_map:
            self.on_map = time
        self.last = (time, pose, track)
        self.correction = combine(pose, reverse(odom))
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
