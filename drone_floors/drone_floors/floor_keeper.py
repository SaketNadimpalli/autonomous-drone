"""
Keep a map for each floor, and say which floor the drone is on. The rule is in floors.py.

In:   floor_1/map, floor_2/map and so on (nav_msgs/OccupancyGrid). Each floor has its own SLAM
      stairs (drone_msgs/Stairs), marked by hand. They say how high the other floors are
      odom (nav_msgs/Odometry), for the drone's height
Out:  floors (drone_msgs/Floors): all maps, how high each floor is, and where the drone is
      map (nav_msgs/OccupancyGrid), only the map of the floor the drone is on. For the explorer
      and RViz
"""
from drone_msgs.msg import Floors, Stairs
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from drone_floors.floors import choose_floor, levels_of


class FloorKeeper(Node):

    def __init__(self):
        super().__init__('floor_keeper')
        count = self.declare_parameter('floors', 2).value
        self.maps = [OccupancyGrid() for _ in range(count)]
        self.levels = [0.0]
        self.number, self.between = 1, False
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Floors, 'floors', kept)
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', kept)
        for i in range(count):
            self.create_subscription(
                OccupancyGrid, f'floor_{i + 1}/map', lambda msg, i=i: self.on_map(i, msg), kept)
        self.create_subscription(Stairs, 'stairs', self.on_stairs, kept)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.publish()

    def on_map(self, i, msg):
        self.maps[i] = msg
        self.publish()
        if i == self.number - 1:
            self.publish_map()

    def on_stairs(self, msg):
        levels = levels_of(head.z for head in msg.heads)
        if len(levels) > len(self.maps):
            self.get_logger().error(
                f'The stairs lead to {len(levels)} floors, but it was started for '
                f'{len(self.maps)}. Launch with max_floors:={len(levels)}.')
            levels = levels[:len(self.maps)]
        self.levels = levels
        self.publish()
        self.publish_map()

    def on_odom(self, msg):
        before = self.number, self.between
        self.number, self.between = choose_floor(
            msg.pose.pose.position.z, self.levels, *before)
        if (self.number, self.between) == before:
            return
        self.get_logger().info(f'Leaving floor {self.number}.' if self.between
                               else f'On floor {self.number}.')
        self.publish()
        if self.number != before[0]:
            self.publish_map()

    def publish(self):
        msg = Floors(number=self.number, between=self.between, levels=self.levels,
                     maps=self.maps[:len(self.levels)])
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)

    def publish_map(self):
        msg = self.maps[self.number - 1]
        if msg.info.width:
            # So that RViz draws it at the right height.
            msg.info.origin.position.z = self.levels[self.number - 1]
            self.map_pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(FloorKeeper())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
