"""
Publish where the drone can safely fly. The maths is in safety.py.

In:   map (nav_msgs/OccupancyGrid), from SLAM
      voxels (sensor_msgs/PointCloud2), the solid cubes of the 3D map. Without them it uses only
      the map
      flying (std_msgs/Bool), and the map -> base_link transform, for the drone's height
Out:  safety_map (nav_msgs/OccupancyGrid), the same squares: -1 not seen yet, 0 to 90 free
      (higher is closer to a wall), 100 blocked. It is for the height the drone is at now
      obstacles (sensor_msgs/PointCloud2), what the 3D map added, for the follower and RViz
"""
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from drone_planning import grid
from drone_planning.safety import extra_walls, level_with, safety_map


class SafetyMap(Node):

    def __init__(self):
        super().__init__('safety_map')
        radius = self.declare_parameter('drone_radius', 0.39).value
        margin = self.declare_parameter('margin', 0.05).value
        self.clearance = radius + margin
        self.comfort = self.declare_parameter('comfort', 0.9).value
        room = self.declare_parameter('height_margin', 0.1).value
        self.below = self.declare_parameter('drone_below', 0.24).value + room
        self.above = self.declare_parameter('drone_above', 0.15).value + room
        self.map = None
        self.cubes = np.zeros((0, 3), np.float32)
        self.extra = None           # squares the 3D map added to the last safety map
        self.flying = False

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        # Transient local: a node that starts later still gets the newest map.
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, 'safety_map', qos)
        self.obstacle_pub = self.create_publisher(PointCloud2, 'obstacles', qos)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, qos)
        self.create_subscription(PointCloud2, 'voxels', self.on_voxels, qos)
        self.create_subscription(Bool, 'flying', self.on_flying, qos)

    def on_flying(self, msg):
        self.flying = msg.data

    def on_map(self, msg):
        self.map = msg
        self.publish(self.find_extra())

    def on_voxels(self, msg):
        """Do not wait for the next map if the camera has just seen something new."""
        self.cubes = grid.cloud_points(msg)
        if self.map is not None:
            extra = self.find_extra()
            if self.extra is None or not np.array_equal(extra, self.extra):
                self.publish(extra)

    def find_extra(self):
        """Return which squares of the map have a cube level with the drone."""
        try:
            height = self.tf.lookup_transform(
                'map', 'base_link', Time()).transform.translation.z
        except TransformException:
            height = None
        cubes = self.cubes
        if height is None or not self.flying:
            cubes = cubes[:0]       # on the ground, the floor itself is level with the drone
            height = 0.0
        places = level_with(cubes, height, self.below, self.above)
        return extra_walls(grid.values(self.map), grid.squares(self.map.info, places))

    def publish(self, extra):
        self.extra = extra
        info = self.map.info
        cost = safety_map(grid.values(self.map), info.resolution, self.clearance, self.comfort,
                          extra=extra)
        # First the obstacles, so that the follower knows them before the new route.
        self.obstacle_pub.publish(grid.points_cloud(
            self.map.header, [(*grid.middle(info, s), 0.0) for s in np.argwhere(extra)]))
        self.pub.publish(OccupancyGrid(
            header=self.map.header, info=info, data=cost.ravel().tolist()))


def main():
    rclpy.init()
    try:
        rclpy.spin(SafetyMap())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
