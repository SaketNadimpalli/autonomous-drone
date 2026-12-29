"""
Pass lidar scans on only while the drone is at a height where they are useful.

In:   scan (sensor_msgs/LaserScan), odom (nav_msgs/Odometry)
Out:  scan_flying (sensor_msgs/LaserScan), the same scans while flying, to find the position
      scan_mapping (sensor_msgs/LaserScan), only those near the usual height, to draw the map

SLAM keeps its first scan for good. One taken on the ground would spoil the map: PX4's
heading still shifts during takeoff, and low scans see furniture that the drone flies over.
Scans from high up would draw the tops of doorways as walls.
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanFilter(Node):

    def __init__(self):
        super().__init__('scan_filter')
        self.min_height = self.declare_parameter('min_height', 0.8).value
        self.max_height = self.declare_parameter('max_mapping_height', 1.5).value
        self.flying = self.mapping = False
        self.pub = self.create_publisher(LaserScan, 'scan_flying', qos_profile_sensor_data)
        self.map_pub = self.create_publisher(LaserScan, 'scan_mapping', qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def on_odom(self, msg):
        flying = msg.pose.pose.position.z > self.min_height
        if flying != self.flying:
            self.get_logger().info('High enough to use the lidar.' if flying
                                   else f'Below {self.min_height} m: not using the lidar.')
        self.flying = flying
        self.mapping = flying and msg.pose.pose.position.z < self.max_height

    def on_scan(self, msg):
        if self.flying:
            self.pub.publish(msg)
        if self.mapping:
            self.map_pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(ScanFilter())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
