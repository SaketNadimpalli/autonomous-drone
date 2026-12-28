"""
Plan a route from the drone to a goal. The maths is in astar.py.

In:   safety_map (nav_msgs/OccupancyGrid), goal_pose (geometry_msgs/PoseStamped, from RViz's
      "2D Goal Pose" button), and the map -> base_footprint transform
Out:  path (nav_msgs/Path), the corners of the route, on the map. Empty when there is none

Every new safety map brings a new route, so it adapts as the drone sees more of the house.
"""
import math
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from drone_planning.astar import find_route, nearest_free, square_prices, straighten

BLOCKED = 100
UNKNOWN = -1


class Planner(Node):

    def __init__(self):
        super().__init__('planner')
        self.wall_penalty = self.declare_parameter('wall_penalty', 4.0).value
        self.escape = self.declare_parameter('escape_distance', 0.5).value
        self.arrived = self.declare_parameter('arrived_distance', 0.2).value
        self.map = None
        self.goal = None
        self.problem = None         # what was last reported, so it is only said once
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Path, 'path', qos)
        self.create_subscription(OccupancyGrid, 'safety_map', self.on_map, qos)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 10)

    # ---------- inputs ----------
    def on_map(self, msg):
        self.map = msg
        if self.goal is not None:
            self.plan()

    def on_goal(self, msg):
        if msg.header.frame_id != 'map':
            self.get_logger().error(
                f'Goals must be in the map frame, not "{msg.header.frame_id}".')
            return
        self.goal = msg
        self.problem = None
        self.plan(new=True)

    # ---------- planning ----------
    def plan(self, new=False):
        """Publish a route to the goal, or say why there is none."""
        began = time.monotonic()
        corners, problem = self.route()
        if problem == 'arrived':
            self.get_logger().info('At the goal.')
            self.goal = None
        elif problem and problem != self.problem:
            self.get_logger().warn(f'No route: {problem}')
        elif corners and (new or self.problem):
            length = sum(math.dist(a, b) for a, b in zip(corners, corners[1:]))
            self.get_logger().info(f'Route found: {length:.1f} m, {len(corners)} points, '
                                   f'in {(time.monotonic() - began) * 1000:.0f} ms.')
        self.problem = problem
        self.publish(corners)

    def route(self):
        """Return the corners of the route in metres and None, or an empty list and why not."""
        if self.map is None:
            return [], 'there is no map yet. Take off first.'
        try:
            here = self.tf.lookup_transform('map', 'base_footprint', Time()).transform.translation
        except TransformException as error:
            return [], f'the drone is not on the map yet ({error}).'
        drone = (here.x, here.y)
        target = (self.goal.pose.position.x, self.goal.pose.position.y)
        if math.dist(drone, target) < self.arrived:
            return [], 'arrived'

        info = self.map.info
        cost = np.array(self.map.data, np.int8).reshape(info.height, info.width)
        price = square_prices(cost, self.wall_penalty)
        goal = self.square(target)
        if goal is None or cost[goal] == UNKNOWN:
            return [], 'the drone has not seen the goal yet.'
        if cost[goal] == BLOCKED:
            return [], 'the goal is too close to a wall or to an unseen place.'
        # Close to a wall the drone sits in a blocked square. Leave by the nearest free one.
        near = ((drone[1] - info.origin.position.y) / info.resolution - 0.5,
                (drone[0] - info.origin.position.x) / info.resolution - 0.5)
        start = nearest_free(price, near, self.escape / info.resolution)
        if start is None:
            return [], 'the drone is too far inside a blocked area.'
        squares = find_route(price, start, goal)
        if squares is None:
            return [], 'the goal cannot be reached through the places seen so far.'
        middle = [self.place(square) for square in straighten(price, squares)]
        # Use the exact ends, not the middles of their squares.
        inside = math.dist(drone, middle[0]) < info.resolution
        return [drone, *middle[1 if inside else 0:-1], target], None

    def square(self, place):
        """Return the (row, column) of a place in metres, or None if it is off the map."""
        info = self.map.info
        c = math.floor((place[0] - info.origin.position.x) / info.resolution)
        r = math.floor((place[1] - info.origin.position.y) / info.resolution)
        return (r, c) if 0 <= r < info.height and 0 <= c < info.width else None

    def place(self, square):
        """Return the middle of a square in metres."""
        info = self.map.info
        return (info.origin.position.x + (square[1] + 0.5) * info.resolution,
                info.origin.position.y + (square[0] + 0.5) * info.resolution)

    def publish(self, corners):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in corners:
            pose = PoseStamped(header=path.header)
            pose.pose.position.x, pose.pose.position.y = x, y
            path.poses.append(pose)
        if path.poses:
            path.poses[-1].pose.orientation = self.goal.pose.orientation
        self.pub.publish(path)


def main():
    rclpy.init()
    try:
        rclpy.spin(Planner())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
