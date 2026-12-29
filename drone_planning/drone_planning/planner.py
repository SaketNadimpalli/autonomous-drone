"""
Plan a route from the drone to a goal. The maths is in astar.py.

In:   safety_layers (drone_msgs/SafetyLayers), where it can fly at each height
      goal_pose (geometry_msgs/PoseStamped). RViz's "2D Goal Pose" button has no height and
      sends 0, which means the click_height setting
      the map -> base_link transform
Out:  path (nav_msgs/Path), the corners of the route with their heights, on the map. Empty when
      there is none

      goal (geometry_msgs/PoseStamped), the goal with its height filled in, for the follower. The
      path has the same time stamp as its goal, so the two can be matched

If there is a way through places the drone has seen, it takes that. If not, it plans through hidden
space, where the camera still has to look, but only sends the part before it. From there the drone
sees more, and the next route goes further.

Every new set of safety maps brings a new route, so it adapts as the drone sees more of the house.
"""
import math
import time

from drone_msgs.msg import SafetyLayers
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from drone_planning import grid
from drone_planning.astar import find_route, joined, nearest_free, square_prices, straighten
from drone_planning.safety import BLOCKED, HIDDEN, UNKNOWN

TOO_SHORT = 0.15        # m, a first part shorter than this does not help to see more


class Planner(Node):

    def __init__(self):
        super().__init__('planner')
        self.wall_penalty = self.declare_parameter('wall_penalty', 4.0).value
        self.escape = self.declare_parameter('escape_distance', 0.5).value
        self.arrived = self.declare_parameter('arrived_distance', 0.2).value
        self.hidden_price = self.declare_parameter('hidden_price', 5.0).value
        self.climb_price = self.declare_parameter('climb_price', 2.0).value
        self.declare_parameter('click_height', 1.2)     # read for each goal: change it any time
        self.map = None
        self.price = None           # hidden squares are inf
        self.guess = None           # the same, but hidden squares only have a high price
        self.goal = None
        self.problem = None         # what was last reported, so it is only said once
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Path, 'path', qos)
        self.goal_pub = self.create_publisher(PoseStamped, 'goal', 10)
        self.create_subscription(SafetyLayers, 'safety_layers', self.on_map, qos)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 10)

    # ---------- inputs ----------
    def on_map(self, msg):
        self.map = grid.Layers(msg)
        self.price = square_prices(self.map.cost, self.wall_penalty)
        self.guess = np.where(self.map.cost == HIDDEN, self.hidden_price, self.price)
        if self.goal is not None:
            self.plan()

    def on_goal(self, msg):
        if msg.header.frame_id != 'map':
            self.get_logger().error(
                f'Goals must be in the map frame, not "{msg.header.frame_id}".')
            return
        if msg.pose.position.z == 0.0:
            msg.pose.position.z = self.get_parameter('click_height').value
        if msg.header.stamp.sec == msg.header.stamp.nanosec == 0:
            msg.header.stamp = self.get_clock().now().to_msg()
        self.goal = msg
        self.goal_pub.publish(msg)
        self.problem = None
        self.plan(new=True)

    # ---------- planning ----------
    def plan(self, new=False):
        """Publish a route to the goal, or say why there is none."""
        began = time.monotonic()
        asked = self.goal
        corners, problem = self.route()
        if problem == 'arrived':
            self.get_logger().info('At the goal.')
            self.goal = None
        elif problem and problem != self.problem:
            self.get_logger().warn(f'No route: {problem}')
        elif corners and (new or self.problem):
            length = sum(math.dist(a, b) for a, b in zip(corners, corners[1:]))
            heights = [corner[2] for corner in corners]
            self.get_logger().info(f'Route found: {length:.1f} m, {len(corners)} points, '
                                   f'{min(heights):.1f} to {max(heights):.1f} m high, '
                                   f'in {(time.monotonic() - began) * 1000:.0f} ms.')
        self.problem = problem
        self.publish(corners, asked)

    def route(self):
        """Return the corners of the route in metres and None, or an empty list and why not."""
        if self.map is None:
            return [], 'there is no map yet. Take off first.'
        try:
            here = self.tf.lookup_transform('map', 'base_link', Time()).transform.translation
        except TransformException as error:
            return [], f'the drone is not on the map yet ({error}).'
        drone = (here.x, here.y, here.z)
        p = self.goal.pose.position
        target = (p.x, p.y, p.z)
        if math.dist(drone, target) < self.arrived:
            return [drone, target], 'arrived'

        layers, price = self.map, self.price
        size = layers.info.resolution
        if round(layers.exact_square(target)[0]) not in range(len(price)):
            top = layers.lowest + (len(price) - 1) * layers.spacing
            return [], f'the goal must be {layers.lowest:.1f} to {top:.1f} m high.'
        goal = layers.square(target)
        if goal is None or layers.cost[goal] == UNKNOWN:
            return [], 'the drone has not seen the goal yet.'
        if layers.cost[goal] == BLOCKED:
            return [], 'the goal is too close to a wall or to an unseen place.'
        # Close to a wall the drone sits in a blocked square. Leave by the nearest free one.
        start = nearest_free(price, layers.exact_square(drone), self.escape / size, layers.rise)
        if start is None:
            return [], 'the drone is too far inside a blocked area.'
        rise = layers.rise * self.climb_price
        known = joined(price, start, goal)
        squares = find_route(price if known else self.guess, start, goal, rise)
        if squares is None:
            return [], 'the goal cannot be reached through the places seen so far.'
        seen = next((i for i, s in enumerate(squares) if not math.isfinite(price[s])), None)
        if seen is not None:
            # Only fly the part that has been seen. The drone looks further from there.
            target = layers.middle(squares[seen - 1])
            squares = squares[:seen]
            if math.dist(drone, target) < TOO_SHORT:
                return [], 'the drone cannot see enough of the way from here.'
        middle = [layers.middle(square) for square in straighten(price, squares, rise)]
        # Use the exact ends, not the middles of their squares.
        inside = (math.dist(drone[:2], middle[0][:2]) < size
                  and abs(drone[2] - middle[0][2]) < layers.spacing)
        return [drone, *middle[1 if inside else 0:-1], target], None

    def publish(self, corners, goal):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = goal.header.stamp
        for x, y, z in corners:
            pose = PoseStamped(header=path.header)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
            path.poses.append(pose)
        if path.poses:
            path.poses[-1].pose.orientation = goal.pose.orientation
        self.pub.publish(path)


def main():
    rclpy.init()
    try:
        rclpy.spin(Planner())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
