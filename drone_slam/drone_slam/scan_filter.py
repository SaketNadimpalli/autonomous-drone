"""
Pass lidar scans on to SLAM only while the drone is up at flying height.

In:   scan (sensor_msgs/LaserScan), odom (nav_msgs/Odometry)
Out:  scan_flying (sensor_msgs/LaserScan), the same scans, unchanged
      map -> odom, fixed at zero, but only until SLAM gets its first scan and takes over

SLAM keeps its first scan for good. One taken on the ground would spoil the map: PX4's
heading still shifts during takeoff, and low scans see furniture that the drone flies over.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster


class ScanFilter(Node):

    def __init__(self):
        super().__init__('scan_filter')
        self.min_height = self.declare_parameter('min_height', 0.8).value
        self.flying = False
        self.slam_started = False
        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(LaserScan, 'scan_flying', qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def on_odom(self, msg):
        flying = msg.pose.pose.position.z > self.min_height
        if flying != self.flying:
            self.get_logger().info('Sending scans to SLAM.' if flying
                                   else f'Below {self.min_height} m: SLAM gets no scans.')
        self.flying = flying
        if not self.slam_started:
            # SLAM has no map frame yet, and without one RViz shows nothing before takeoff.
            start = TransformStamped(child_frame_id='odom')
            start.header.stamp = msg.header.stamp
            start.header.frame_id = 'map'
            self.tf.sendTransform(start)        # a new transform is zero: map and odom match

    def on_scan(self, msg):
        if self.flying:
            self.slam_started = True
            self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(ScanFilter())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
