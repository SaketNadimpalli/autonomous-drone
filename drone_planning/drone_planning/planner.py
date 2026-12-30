"""
Plan a route from the drone to a goal. The maths is in astar.py.

In:   safety_layers (drone_msgs/SafetyLayers), where it can fly at each height, on all floors
      floors (drone_msgs/Floors), for the floor the drone is on
      goal_pose (geometry_msgs/PoseStamped). RViz's "2D Goal Pose" button has no height and
      sends 0, which means the click_height setting, above the floor the drone is on
      flying (std_msgs/Bool) and cmd_vel (geometry_msgs/Twist): landing, or a person taking over,
      drops the goal
      the map -> base_link transform
Out:  path (nav_msgs/Path), the corners of the route with their heights, on the map. Empty when
      there is none

      goal (geometry_msgs/PoseStamped), the goal with its height filled in, for the follower. The
      path has the same time stamp as its goal, so the two can be matched. While the drone goes
      somewhere to look, this is the place to look from

If there is a way through places the drone has seen, it takes that. If not, it plans through hidden
space, where the camera still has to look, but only sends the part before it. From there the drone
sees more, and the next route goes further. If it is too close to see the way, it first goes to a
spot where it can: look.py chooses that.

Every new set of safety maps brings a new route, so it adapts as the drone sees more of the house.
"""
import math
import time

from drone_msgs.msg import Floors, SafetyLayers
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from drone_planning import grid
from drone_planning.astar import find_route, joined, nearest_free, square_prices, straighten
from drone_planning.look import choose_spot, hidden_part
from drone_planning.safety import BLOCKED, HIDDEN, UNKNOWN

LOOK_TIME = 1.0         # s to stand and look, so that the 3D map can catch up
LOOK_TIMEOUT = 20.0     # s to get to the spot to look from
FACING = 0.15           # rad, close enough to facing what it wants to see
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
        self.view = math.radians(self.declare_parameter('camera_half_view', 26.0).value)
        self.view_range = self.declare_parameter('camera_range', 3.5).value
        self.clearance = self.declare_parameter('clearance', 0.44).value
        self.body = self.declare_parameter('drone_reach', 0.34).value
        self.map = None
        self.level = 0.0            # of the floor the drone is on
        self.flying = False
        self.look = None            # where to look from, as a goal, while going there
        self.look_began = 0.0
        self.looking_since = None   # when it got there
        self.tried = []             # squares it has already looked from, for this goal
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
        self.create_subscription(Floors, 'floors', self.on_floors, qos)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 10)
        self.create_subscription(Bool, 'flying', self.on_flying, qos)
        self.create_subscription(Twist, 'cmd_vel', self.on_person, 10)

    # ---------- inputs ----------
    def on_map(self, msg):
        self.map = grid.Layers(msg)
        self.price = square_prices(self.map.cost, self.wall_penalty)
        self.guess = np.where(self.map.cost == HIDDEN, self.hidden_price, self.price)
        if self.goal is not None:
            self.plan()

    def on_floors(self, msg):
        self.level = msg.levels[msg.number - 1]

    def on_goal(self, msg):
        if msg.header.frame_id != 'map':
            self.get_logger().error(
                f'Goals must be in the map frame, not "{msg.header.frame_id}".')
            return
        if msg.pose.position.z == 0.0:
            msg.pose.position.z = self.level + self.get_parameter('click_height').value
        if msg.header.stamp.sec == msg.header.stamp.nanosec == 0:
            msg.header.stamp = self.get_clock().now().to_msg()
        if not self.flying:
            self.goal_pub.publish(msg)      # the follower says why nothing happens
            return
        self.goal, self.look, self.tried = msg, None, []
        self.goal_pub.publish(msg)
        self.problem = None
        self.plan(new=True)

    def on_flying(self, msg):
        self.flying = msg.data
        if not msg.data:
            self.goal = self.look = None

    def on_person(self, _msg):
        # Or else it could send the follower off again after looking.
        self.goal = self.look = None

    # ---------- looking ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def go_and_look(self, squares, start, drone):
        """Set off to a spot from where the camera can see the hidden part of a route."""
        layers = self.map
        size = layers.info.resolution
        hidden = hidden_part(squares, layers.cost, HIDDEN, 0.5 / size)
        target = hidden[0]
        # The drone's own size must fit in what it sees, and this is how much higher or lower
        # that reaches than the camera.
        step = max(abs(layers.middle(s)[2] - drone[2]) for s in hidden) + self.body
        nearest = step / math.tan(self.view) + self.clearance
        spot = choose_spot(layers.cost, self.price, start, target, nearest / size,
                           self.view_range / size, self.tried, BLOCKED, UNKNOWN)
        if spot is None:
            return False
        self.tried.append(spot)
        x, y, z = layers.middle(spot)
        there = layers.middle(target)
        heading = math.atan2(there[1] - y, there[0] - x)
        look = PoseStamped()
        look.header.frame_id = 'map'
        look.header.stamp = self.get_clock().now().to_msg()
        look.pose.position.x, look.pose.position.y, look.pose.position.z = x, y, z
        look.pose.orientation.z, look.pose.orientation.w = (
            math.sin(heading / 2), math.cos(heading / 2))
        self.look, self.look_began, self.looking_since = look, self.now(), None
        self.get_logger().info(f'Going to {x:.1f}, {y:.1f} first, to see the way.')
        self.goal_pub.publish(look)
        return True

    def done_looking(self, drone, heading):
        """Return True once the drone has stood at the spot for a while, or cannot get there."""
        p, q = self.look.pose.position, self.look.pose.orientation
        turn = math.remainder(2 * math.atan2(q.z, q.w) - heading, 2 * math.pi)
        if math.dist(drone, (p.x, p.y, p.z)) < self.arrived and abs(turn) < FACING:
            self.looking_since = self.looking_since or self.now()
            return self.now() - self.looking_since > LOOK_TIME
        return self.now() - self.look_began > LOOK_TIMEOUT

    def carry_on(self):
        """Go back to the real goal. A new stamp makes the follower take it as a new one."""
        self.look = None
        self.goal.header.stamp = self.get_clock().now().to_msg()
        self.goal_pub.publish(self.goal)

    # ---------- planning ----------
    def plan(self, new=False):
        """Publish a route to the goal, or say why there is none."""
        began = time.monotonic()
        corners, problem = self.route()
        asked = self.look or self.goal      # after route(), which may change it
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
            found = self.tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException as error:
            return [], f'the drone is not on the map yet ({error}).'
        here, q = found.translation, found.rotation
        drone = (here.x, here.y, here.z)
        heading = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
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
            return [], ('the drone has not seen the goal yet. If it is on another floor, take the '
                        'stairs first.')
        if layers.cost[goal] == BLOCKED:
            return [], ('the goal is too close to a wall or to an unseen place, or is between '
                        'two floors.')
        # Close to a wall the drone sits in a blocked square. Leave by the nearest free one.
        start = nearest_free(price, layers.exact_square(drone), self.escape / size, layers.rise)
        if start is None:
            return [], 'the drone is too far inside a blocked area.'
        known = joined(price, start, goal)
        if self.look is not None:
            if known or self.done_looking(drone, heading):
                self.carry_on()
            else:
                p = self.look.pose.position
                spot = (p.x, p.y, p.z)
                return self.corners(start, layers.square(spot), drone, spot)

        if known:
            return self.corners(start, goal, drone, target)
        rise = layers.rise * self.climb_price
        squares = find_route(self.guess, start, goal, rise)
        if squares is None:
            return [], 'the goal cannot be reached through the places seen so far.'
        # Only fly the part that has been seen. The drone looks further from there.
        seen = next(i for i, s in enumerate(squares) if not math.isfinite(price[s]))
        end = squares[seen - 1]
        if math.dist(drone, layers.middle(end)) > TOO_SHORT:
            return self.corners(start, end, drone, layers.middle(end))
        if self.go_and_look(squares, start, drone):
            return self.corners(start, self.tried[-1], drone, layers.middle(self.tried[-1]))
        return [], 'the drone cannot find a place to see the way from. Fly around a little.'

    def corners(self, start, end, drone, target):
        """Return the corners in metres of the cheapest route between two squares, and None."""
        layers, price = self.map, self.price
        rise = layers.rise * self.climb_price
        squares = find_route(price, start, end, rise)
        if squares is None:
            return [], 'the way to where it wants to look is blocked.'
        middle = [layers.middle(square) for square in straighten(price, squares, rise)]
        # Use the exact ends, not the middles of their squares.
        inside = (math.dist(drone[:2], middle[0][:2]) < layers.info.resolution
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
