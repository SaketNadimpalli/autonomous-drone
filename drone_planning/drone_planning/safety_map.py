"""
Publish where the drone can safely fly, at each height. The maths is in safety.py and lane.py.

In:   floors (drone_msgs/Floors), SLAM's map of each floor, and which one the drone is on
      voxel_grid (drone_msgs/VoxelGrid), the 3D map. Without it, only the usual height is used
      glass (drone_msgs/Glass), marked by hand. It counts as a wall at every height of its floor
      stairs (drone_msgs/Stairs), marked by hand: the only way from one floor to another
      flying (std_msgs/Bool), and the map -> base_link transform, for the drone's height
Out:  safety_layers (drone_msgs/SafetyLayers), a safety map for each height, for the planner
      and the follower
      safety_map (nav_msgs/OccupancyGrid), only the one for the usual height on the drone's floor,
      for the explorer and RViz: -1 not seen yet, 0 to 90 free (higher is closer to a wall), 100
      blocked
      obstacles (sensor_msgs/PointCloud2), what the lidar misses at the height the drone is at
      now, and all glass on its floor, for the follower and RViz

At the usual height and at its own, the drone may also fly where the camera has not looked yet:
the lidar has seen all round, and the drone faces the way it flies. At any other height, the
camera must have seen that the space is free. If not, it is marked as hidden, -2.

The layers of all floors are one stack, with only the stairs joining them. So the planner finds its
way to another floor like to any other place.
"""
from array import array
import copy

from drone_msgs.msg import Floors, Glass, SafetyLayers, Stairs, VoxelGrid
from nav_msgs.msg import MapMetaData, OccupancyGrid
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
from drone_planning.cubes import Cubes
from drone_planning.lane import Lane
from drone_planning.safety import BLOCKED, extra_walls, safety_map, UNKNOWN, WALL

STOP_ROOM = 0.03        # m above and below the drone where something solid makes it stop


class SafetyMap(Node):

    def __init__(self):
        super().__init__('safety_map')
        self.radius = self.declare_parameter('drone_radius', 0.39).value
        margin = self.declare_parameter('margin', 0.05).value
        self.clearance = self.radius + margin
        self.comfort = self.declare_parameter('comfort', 0.9).value
        room = self.declare_parameter('height_margin', 0.1).value
        feet = self.declare_parameter('drone_below', 0.24).value
        top = self.declare_parameter('drone_above', 0.15).value
        self.below, self.above = feet + room, top + room
        # Stopping needs less room than planning, or the drone would get stuck under a ceiling
        # whenever it flies a few cm too high.
        self.stop_below, self.stop_above = feet + STOP_ROOM, top + STOP_ROOM
        self.usual = self.declare_parameter('usual_height', 1.2).value
        self.lowest = self.declare_parameter('lowest', 0.8).value
        self.highest = self.declare_parameter('highest', 2.0).value
        self.spacing = self.declare_parameter('layer_spacing', 0.2).value
        self.floors = None
        self.cubes = None
        self.glass = None
        self.lanes = []
        self.flying = False
        self.others = {}            # layers of the floors the drone is not on. They do not change

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        # Transient local: a node that starts later still gets the newest map.
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.layers_pub = self.create_publisher(SafetyLayers, 'safety_layers', qos)
        self.pub = self.create_publisher(OccupancyGrid, 'safety_map', qos)
        self.obstacle_pub = self.create_publisher(PointCloud2, 'obstacles', qos)
        self.create_subscription(Floors, 'floors', self.on_floors, qos)
        self.create_subscription(VoxelGrid, 'voxel_grid', self.on_voxels, qos)
        self.create_subscription(Glass, 'glass', self.on_glass, qos)
        self.create_subscription(Stairs, 'stairs', self.on_stairs, qos)
        self.create_subscription(Bool, 'flying', self.on_flying, qos)

    # ---------- inputs ----------
    def on_flying(self, msg):
        self.flying = msg.data

    def on_floors(self, msg):
        if self.floors is None or msg.number != self.floors.number \
                or msg.levels != self.floors.levels:
            self.others = {}
        self.floors = msg
        self.publish()

    def on_voxels(self, msg):
        """Do not wait for the next map: the camera may have just seen something new."""
        self.cubes = Cubes(msg)
        self.publish()

    def on_glass(self, msg):
        self.glass = msg
        self.others = {}
        self.publish()

    def on_stairs(self, msg):
        self.lanes = [Lane((a.x, a.y, a.z), (b.x, b.y, b.z), msg.width, msg.landing, self.usual)
                      for a, b in zip(msg.feet, msg.heads)
                      if (a.x, a.y) != (b.x, b.y)]
        self.others = {}
        self.publish()

    def height(self):
        """Return the height of the drone, or None if it is not flying."""
        try:
            found = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        return found.transform.translation.z if self.flying else None

    # ---------- making the maps ----------
    def publish(self):
        # SLAM has nothing for a new floor at first. The floor the drone came from fills in.
        floors = self.floors
        if floors is None:
            return
        on = floors.number - 1
        base = floors.maps[on] if floors.maps[on].info.width else next(
            (m for m in floors.maps if m.info.width), None)
        if base is None:
            return
        now = self.height()
        # First the obstacles, so that the follower knows them before the new route.
        seen = floors.maps[on]
        if not seen.info.width:
            seen = OccupancyGrid(header=base.header, info=base.info,
                                 data=array('b', bytes(len(base.data))))
        self.publish_obstacles(seen, floors.levels[on], now)

        info, places = self.whole_house(base.info)
        heights = self.heights()
        stack = np.full((len(heights), info.height, info.width), BLOCKED, np.int8)
        for i, level in enumerate(floors.levels):
            mine = [k for k, h in enumerate(heights)
                    if self.lowest - 0.55 * self.spacing < h - level
                    < self.highest + 0.55 * self.spacing]
            stack[mine] = UNKNOWN
            if not floors.maps[i].info.width:
                continue
            if i == on:
                layers = self.floor_layers(i, heights[mine], now)
            else:
                if i not in self.others:
                    self.others[i] = self.floor_layers(i, heights[mine], None)
                layers = self.others[i]
            rows, columns = self.part(info, floors.maps[i].info)
            stack[np.ix_(mine, rows, columns)] = layers
        for lane in self.lanes:
            lane.paint(stack, heights, places)
        self.layers_pub.publish(SafetyLayers(
            header=base.header, info=info, lowest=heights[0], spacing=self.spacing,
            layers=len(stack), data=array('b', stack.tobytes())))

        if floors.maps[on].info.width:
            usual = np.abs(heights - floors.levels[on] - self.usual).argmin()
            rows, columns = self.part(info, base.info)
            shown = OccupancyGrid(header=base.header, info=copy.deepcopy(base.info))
            shown.info.origin.position.z = floors.levels[on]
            shown.data = array('b', stack[usual][np.ix_(rows, columns)].tobytes())
            self.pub.publish(shown)

    def heights(self):
        """Return the heights of all layers. The usual height is exactly one of them."""
        down = int((self.usual - self.lowest) / self.spacing + 1e-6)
        up = int((self.floors.levels[-1] + self.highest - self.usual) / self.spacing + 1e-6)
        return self.usual + np.arange(-down, up + 1) * self.spacing

    def whole_house(self, base):
        """
        Return the size and place of a grid around all floors and stairs, and its squares' middles.

        Its squares are exactly those of the base map. The others are moved by up to half a square.
        """
        size = base.resolution
        low, high = [], []
        for found in self.floors.maps:
            if found.info.width:
                first = self.offset(base, found.info)
                low.append(first)
                high.append((first[0] + found.info.height, first[1] + found.info.width))
        for lane in self.lanes:
            ends = grid.squares(base, lane.ends())
            low.append(tuple(ends.min(axis=0) - 2))
            high.append(tuple(ends.max(axis=0) + 3))
        r, c = (int(v) for v in np.min(low, axis=0))
        height, width = (int(v) for v in np.max(high, axis=0) - (r, c))
        info = MapMetaData(resolution=size, width=width, height=height)
        info.origin.position.x = base.origin.position.x + c * size
        info.origin.position.y = base.origin.position.y + r * size
        x = info.origin.position.x + (np.arange(width) + 0.5) * size
        y = info.origin.position.y + (np.arange(height) + 0.5) * size
        return info, np.stack(np.meshgrid(x, y), axis=2).reshape(-1, 2)

    @staticmethod
    def offset(outer, inner):
        """Return the row and column in one grid where another one begins."""
        a, b = outer.origin.position, inner.origin.position
        return (round((b.y - a.y) / outer.resolution), round((b.x - a.x) / outer.resolution))

    def part(self, outer, inner):
        r, c = self.offset(outer, inner)
        return range(r, r + inner.height), range(c, c + inner.width)

    def lidar_with_glass(self, found, level):
        """Return the map as an array, with glass and railings as walls, and which squares are."""
        lidar = grid.values(found)
        clear = lidar <= WALL
        grid.add_glass(lidar, found.info, self.glass, level)
        for lane in self.lanes:
            for a, b in lane.railings(level):
                lidar[tuple(grid.wall_squares(found.info, a, b).T)] = 100
        return lidar, clear & (lidar > WALL)

    def publish_obstacles(self, found, level, now):
        info = found.info
        lidar, glass = self.lidar_with_glass(found, level)
        extra = np.zeros(lidar.shape, bool)
        if self.cubes is not None and now is not None:
            solid, _ = self.cubes.level_with(info, now, self.stop_below, self.stop_above)
            extra = extra_walls(lidar, solid)
        # Glass beside the stairs is marked thicker than it is, and would close the lane.
        panes = np.array([grid.middle(info, s) for s in np.argwhere(glass)]).reshape(-1, 2)
        for lane in self.lanes:
            panes = panes[~lane.beside(panes, lane.width / 2 + 0.1)]
        solid = np.array([grid.middle(info, s) for s in np.argwhere(extra)]).reshape(-1, 2)
        for lane in self.lanes:
            solid = solid[lane.in_the_way(solid, self.radius)]
        points = np.concatenate([solid, panes])
        self.obstacle_pub.publish(grid.points_cloud(
            found.header, np.c_[points, np.full(len(points), level)]))

    def floor_layers(self, i, heights, now):
        """Return the safety map of one floor for each of these heights."""
        found, level = self.floors.maps[i], self.floors.levels[i]
        lidar, _ = self.lidar_with_glass(found, level)
        return np.stack([self.layer(lidar, found.info, height, level + self.usual, now)
                         for height in heights])

    def layer(self, lidar, info, height, usual, now):
        """Return the safety map for one flying height."""
        trust_lidar = any(h is not None and abs(height - h) < 0.75 * self.spacing
                          for h in (usual, now))
        extra = None
        if self.cubes is not None:
            solid, unseen = self.cubes.level_with(info, height, self.below, self.above)
            extra = extra_walls(lidar, solid)
        else:
            unseen = np.ones(lidar.shape, bool)
        return safety_map(lidar, info.resolution, self.clearance, self.comfort,
                          extra=extra, hidden=None if trust_lidar else unseen)


def main():
    rclpy.init()
    try:
        rclpy.spin(SafetyMap())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
