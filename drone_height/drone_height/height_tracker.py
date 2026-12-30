"""
Work out the drone's height from the rangefinder. The maths is in track.py.

In:   range (sensor_msgs/LaserScan with one beam), the distance down
      odom (nav_msgs/Odometry), for the vertical speed and the tilt
      flying (std_msgs/Bool)
      stairs (drone_msgs/Stairs) and the map -> base_link transform, to know when it is over marked
      stairs or their landings. It works without them too
      the base_link -> lidar_sensor_link transform, for where the rangefinder is
Out:  height (geometry_msgs/PointStamped), z is the height of base_link in the odom frame.
      px4_adapter passes it on to PX4
"""
from drone_msgs.msg import Stairs
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from drone_height.track import HeightTrack, STAIRS, steps_below, zone

STILL = 0.02            # m, the distance down changes less than this while standing
STANDING = 1.0          # s of that before it counts as standing on something
TOO_OLD = 0.2           # s, older odometry is not used


def turn(q, v):
    """Turn a vector by a quaternion."""
    # v + 2 * u x (u x v + w * v), where u is the x, y, z part of q
    a = (q.y * v[2] - q.z * v[1] + q.w * v[0],
         q.z * v[0] - q.x * v[2] + q.w * v[1],
         q.x * v[1] - q.y * v[0] + q.w * v[2])
    return (v[0] + 2 * (q.y * a[2] - q.z * a[1]),
            v[1] + 2 * (q.z * a[0] - q.x * a[2]),
            v[2] + 2 * (q.x * a[1] - q.y * a[0]))


class HeightTracker(Node):

    def __init__(self):
        super().__init__('height_tracker')
        self.track = HeightTrack(
            self.declare_parameter('jump', 0.12).value,
            self.declare_parameter('confirm', 3).value,
            self.declare_parameter('gain', 0.3).value)
        self.odom = None
        self.flying = False
        self.stairs = None
        self.mount = None           # where the rangefinder is, and which way it points
        self.still = None           # (since when, distance) while the distance stays the same

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(PointStamped, 'height', 10)
        self.create_subscription(LaserScan, 'range', self.on_range, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, 'flying', self.on_flying, kept)
        self.create_subscription(Stairs, 'stairs', self.on_stairs, kept)

    def on_flying(self, msg):
        self.flying = msg.data

    def on_stairs(self, msg):
        self.stairs = msg

    def on_odom(self, msg):
        self.odom = msg

    def on_range(self, msg):
        time = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        reading = msg.ranges[0]
        if (self.odom is None or not self.find_mount()
                or not msg.range_min < reading < msg.range_max
                or time - Time.from_msg(self.odom.header.stamp).nanoseconds * 1e-9 > TOO_OLD):
            return
        # The spot the beam hits, seen from base_link with the drone's tilt taken out.
        place, beam = self.mount
        q = self.odom.pose.pose.orientation
        hit = turn(q, [p + reading * b for p, b in zip(place, beam)])
        distance = -hit[2]

        if self.is_standing(time, distance):
            self.track.rest(time, distance, self.odom.pose.pose.position.z)
        elif self.track.height is not None:     # None until it has stood still once
            v = self.odom.twist.twist.linear
            before = self.track.surface
            self.track.update(time, distance, turn(q, (v.x, v.y, v.z))[2],
                              *self.what_is_below(hit))
            if abs(self.track.surface - before) > 0.05:
                level = self.track.surface - self.track.floor
                self.get_logger().info(
                    f'Over something {level:.2f} m high.' if level else 'Over the floor.')
        if self.track.height is not None:
            height = PointStamped()
            height.header.stamp = msg.header.stamp
            height.header.frame_id = 'odom'
            height.point.z = self.track.height
            self.pub.publish(height)

    def what_is_below(self, hit):
        """
        Return what zone() and steps_below() say about where the beam hits.

        Without marked stairs that is nothing. hit is that spot, seen from the drone.
        """
        if self.stairs is None or not self.stairs.feet:
            return None, ()
        try:
            place = self.tf.lookup_transform('map', 'base_link', Time()).transform.translation
        except TransformException:
            return None, ()
        spot = place.x + hit[0], place.y + hit[1]
        for a, b, count in zip(self.stairs.feet, self.stairs.heads, self.stairs.steps):
            foot, head = (a.x, a.y, a.z), (b.x, b.y, b.z)
            below = zone(foot, head, self.stairs.landing, spot)
            if below == STAIRS:
                return below, steps_below(foot, head, count, spot)
            if below is not None:
                return below, ()
        return None, ()

    def is_standing(self, time, distance):
        """Return True if the drone has not been flying or moving up or down for a while."""
        if self.flying or self.still is None or abs(distance - self.still[1]) > STILL:
            self.still = (time, distance)
        return time - self.still[0] > STANDING

    def find_mount(self):
        """Look up once where the rangefinder is on the drone. Its beam points along its x."""
        if self.mount is None:
            try:
                found = self.tf.lookup_transform('base_link', 'lidar_sensor_link', Time())
            except TransformException:
                return False
            t = found.transform.translation
            self.mount = ((t.x, t.y, t.z), turn(found.transform.rotation, (1.0, 0.0, 0.0)))
        return True


def main():
    rclpy.init()
    try:
        rclpy.spin(HeightTracker())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
