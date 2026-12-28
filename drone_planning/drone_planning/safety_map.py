"""
Publish where the drone can safely fly. The maths is in safety.py.

In:   map (nav_msgs/OccupancyGrid), from SLAM
Out:  safety_map (nav_msgs/OccupancyGrid), the same squares: -1 not seen yet, 0 to 90 free
      (higher is closer to a wall), 100 blocked
"""
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from drone_planning.safety import safety_map


class SafetyMap(Node):

    def __init__(self):
        super().__init__('safety_map')
        radius = self.declare_parameter('drone_radius', 0.39).value
        margin = self.declare_parameter('margin', 0.05).value
        self.clearance = radius + margin
        self.comfort = self.declare_parameter('comfort', 0.9).value
        # Transient local: a node that starts later still gets the newest map.
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, 'safety_map', qos)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, qos)

    def on_map(self, msg):
        grid = np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
        cost = safety_map(grid, msg.info.resolution, self.clearance, self.comfort)
        self.pub.publish(OccupancyGrid(
            header=msg.header, info=msg.info, data=cost.ravel().tolist()))


def main():
    rclpy.init()
    try:
        rclpy.spin(SafetyMap())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
