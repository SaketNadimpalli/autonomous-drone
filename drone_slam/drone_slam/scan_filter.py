"""
Pass lidar scans on only while the drone is at a height where they are useful.

In:   scan (sensor_msgs/LaserScan), odom (nav_msgs/Odometry)
      floors (drone_msgs/Floors), for the floor the drone is on
Out:  scan_flying (sensor_msgs/LaserScan), the same scans while flying, to find the position
      floor_1/scan_mapping, floor_2/scan_mapping and so on (sensor_msgs/LaserScan), only those near
      the usual height above that floor, to draw its map

SLAM keeps its first scan for good. One taken on the ground would spoil the map: PX4's
heading still shifts during takeoff, and low scans see furniture that the drone flies over.
Scans from high up would draw the tops of doorways as walls.
"""
from drone_msgs.msg import Floors
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import LaserScan


class ScanFilter(Node):

    def __init__(self):
        super().__init__('scan_filter')
        self.min_height = self.declare_parameter('min_height', 0.8).value
        self.max_height = self.declare_parameter('max_mapping_height', 1.5).value
        self.flying = self.mapping = False
        self.number, self.level, self.between = 1, 0.0, False
        self.map_pubs = {}          # by floor
        self.pub = self.create_publisher(LaserScan, 'scan_flying', qos_profile_sensor_data)
        self.create_subscription(Floors, 'floors', self.on_floors, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def on_floors(self, msg):
        self.number, self.between = msg.number, msg.between
        self.level = msg.levels[msg.number - 1]

    def on_odom(self, msg):
        # On the stairs the floor may be anywhere below: just keep going.
        height = msg.pose.pose.position.z - self.level
        flying = self.between or height > self.min_height
        if flying != self.flying:
            self.get_logger().info('High enough to use the lidar.' if flying
                                   else f'Below {self.min_height} m: not using the lidar.')
        self.flying = flying
        self.mapping = flying and not self.between and height < self.max_height

    def on_scan(self, msg):
        if self.flying:
            self.pub.publish(msg)
        if self.mapping:
            self.map_pub().publish(msg)

    def map_pub(self):
        if self.number not in self.map_pubs:
            self.map_pubs[self.number] = self.create_publisher(
                LaserScan, f'floor_{self.number}/scan_mapping', qos_profile_sensor_data)
        return self.map_pubs[self.number]


def main():
    rclpy.init()
    try:
        rclpy.spin(ScanFilter())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
