"""
Publish where the drone can safely fly, at each height. The maths is in safety.py.

In:   map (nav_msgs/OccupancyGrid), from SLAM
      voxel_grid (drone_msgs/VoxelGrid), the 3D map. Without it, only the usual height is used
      flying (std_msgs/Bool), and the map -> base_link transform, for the drone's height
Out:  safety_layers (drone_msgs/SafetyLayers), a safety map for each height, for the planner
      and the follower
      safety_map (nav_msgs/OccupancyGrid), only the one for the usual height, for the explorer
      and RViz: -1 not seen yet, 0 to 90 free (higher is closer to a wall), 100 blocked
      obstacles (sensor_msgs/PointCloud2), what the lidar misses at the height the drone is at
      now, for the follower and RViz

At the usual height and at its own, the drone may also fly where the camera has not looked yet:
the lidar has seen all round, and the drone faces the way it flies. At any other height, the
camera must have seen that the space is free. If not, it is marked as hidden, -2.
"""
from array import array

from drone_msgs.msg import SafetyLayers, VoxelGrid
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
from drone_planning.safety import columns_level_with, extra_walls, safety_map


class Cubes:
    """The 3D map from a VoxelGrid message, looked at from above."""

    def __init__(self, msg):
        self.corner, self.size = msg.corner, msg.size
        count = int(np.prod(msg.shape))
        self.solid, self.free = (
            np.unpackbits(np.frombuffer(bits, np.uint8), count=count)
            .reshape(msg.shape).astype(bool) for bits in (msg.solid, msg.free))

    def level_with(self, info, height, below, above):
        """
        Return the map's squares with something solid level with the drone.

        And say for each square of the map if any cube there has not been seen.
        """
        solid, unseen = columns_level_with(
            self.solid, self.free, self.corner.z, self.size, height, below, above)
        places = (np.argwhere(solid) + 0.5) * self.size + (self.corner.x, self.corner.y)

        # Look up the cube at the middle of each square. Outside the 3D map is not seen.
        origin = info.origin.position
        x = origin.x + (np.arange(info.width) + 0.5) * info.resolution
        y = origin.y + (np.arange(info.height) + 0.5) * info.resolution
        i = np.floor((x - self.corner.x) / self.size).astype(int)
        j = np.floor((y - self.corner.y) / self.size).astype(int)
        across = np.flatnonzero((i >= 0) & (i < unseen.shape[0]))
        up = np.flatnonzero((j >= 0) & (j < unseen.shape[1]))
        on_map = np.ones((info.height, info.width), bool)
        on_map[np.ix_(up, across)] = unseen[np.ix_(i[across], j[up])].T
        return grid.squares(info, places), on_map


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
        self.usual = self.declare_parameter('usual_height', 1.2).value
        lowest = self.declare_parameter('lowest', 0.8).value
        highest = self.declare_parameter('highest', 2.0).value
        self.spacing = self.declare_parameter('layer_spacing', 0.2).value
        # Count from the usual height, so that it is exactly one of the layers.
        down = int((self.usual - lowest) / self.spacing + 1e-6)
        up = int((highest - self.usual) / self.spacing + 1e-6)
        self.heights = [self.usual + i * self.spacing for i in range(-down, up + 1)]
        self.map = None
        self.cubes = None
        self.flying = False

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        # Transient local: a node that starts later still gets the newest map.
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.layers_pub = self.create_publisher(SafetyLayers, 'safety_layers', qos)
        self.pub = self.create_publisher(OccupancyGrid, 'safety_map', qos)
        self.obstacle_pub = self.create_publisher(PointCloud2, 'obstacles', qos)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, qos)
        self.create_subscription(VoxelGrid, 'voxel_grid', self.on_voxels, qos)
        self.create_subscription(Bool, 'flying', self.on_flying, qos)

    def on_flying(self, msg):
        self.flying = msg.data

    def on_map(self, msg):
        self.map = msg
        self.publish()

    def on_voxels(self, msg):
        """Do not wait for the next map: the camera may have just seen something new."""
        self.cubes = Cubes(msg)
        if self.map is not None:
            self.publish()

    def height(self):
        """Return the height of the drone, or None if it is not flying."""
        try:
            found = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        return found.transform.translation.z if self.flying else None

    def publish(self):
        info, lidar = self.map.info, grid.values(self.map)
        now = self.height()
        # First the obstacles, so that the follower knows them before the new route.
        extra = np.zeros(lidar.shape, bool)
        if self.cubes is not None and now is not None:
            solid, _ = self.cubes.level_with(info, now, self.below, self.above)
            extra = extra_walls(lidar, solid)
        self.obstacle_pub.publish(grid.points_cloud(
            self.map.header, [(*grid.middle(info, s), 0.0) for s in np.argwhere(extra)]))

        layers = np.stack([self.layer(lidar, height, now) for height in self.heights])
        self.layers_pub.publish(SafetyLayers(
            header=self.map.header, info=info, lowest=self.heights[0], spacing=self.spacing,
            layers=len(layers), data=array('b', layers.tobytes())))
        usual = layers[self.heights.index(self.usual)]
        self.pub.publish(OccupancyGrid(
            header=self.map.header, info=info, data=array('b', usual.tobytes())))

    def layer(self, lidar, height, now):
        """Return the safety map for one flying height."""
        trust_lidar = any(h is not None and abs(height - h) < 0.75 * self.spacing
                          for h in (self.usual, now))
        extra = None
        if self.cubes is not None:
            solid, unseen = self.cubes.level_with(
                self.map.info, height, self.below, self.above)
            extra = extra_walls(lidar, solid)
        else:
            unseen = np.ones(lidar.shape, bool)
        return safety_map(lidar, self.map.info.resolution, self.clearance, self.comfort,
                          extra=extra, hidden=None if trust_lidar else unseen)


def main():
    rclpy.init()
    try:
        rclpy.spin(SafetyMap())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
