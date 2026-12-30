"""Give the real node its first readings, before it knows any height."""
from drone_height.height_tracker import HeightTracker
from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import LaserScan


def test_it_starts_and_finds_the_height():
    rclpy.init()
    try:
        node = HeightTracker()
        node.mount = (0.0, 0.0, 0.0), (0.0, 0.0, -1.0)      # straight down
        sent = []
        node.pub.publish = sent.append
        for i in range(100):                                # parked for 2 s
            stamp = rclpy.time.Time(nanoseconds=int(1e9 + i * 2e7)).to_msg()
            odom = Odometry()
            odom.header.stamp = stamp
            odom.pose.pose.orientation.w = 1.0
            node.on_odom(odom)
            scan = LaserScan(range_min=0.05, range_max=10.0, ranges=[0.2])
            scan.header.stamp = stamp
            node.on_range(scan)
            assert i > 10 or not sent                       # not known yet
        assert sent[-1].point.z == pytest.approx(0.0, abs=0.01)
    finally:
        rclpy.shutdown()
