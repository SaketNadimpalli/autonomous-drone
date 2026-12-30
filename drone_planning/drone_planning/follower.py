"""
Fly the drone along the planned route. The maths is in follow.py.

In:   path (nav_msgs/Path), with heights, and goal (geometry_msgs/PoseStamped), both from the
      planner
      safety_layers (drone_msgs/SafetyLayers), to keep to free squares and slow down near walls
      scan (sensor_msgs/LaserScan), to stop for things that are not on the map
      obstacles (sensor_msgs/PointCloud2), to stop for things that the lidar cannot see
      stairs (drone_msgs/Stairs). There it keeps facing along them, and never looks around
      odom (nav_msgs/Odometry), how fast the drone is really moving, and which way
      flying (std_msgs/Bool), True while the drone takes velocity commands
      cmd_vel (geometry_msgs/Twist), what a person sends. Any message here drops the route
      the map -> base_link transform
Out:  cmd_vel_auto (geometry_msgs/Twist), body frame. px4_adapter puts cmd_vel before it

It sets off when a goal is clicked. If anything it needs goes missing, it stops and holds. If
there is no way on, it slowly looks around once: SLAM only adds to the map when the drone moves
or turns, so a drone that stands still would never see that the way is clear.
"""
import math

from drone_msgs.msg import SafetyLayers, Stairs
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from drone_planning import grid
from drone_planning.astar import line_price, square_prices
from drone_planning.follow import (choose_carrot, progress, ramp, room_ahead, route_length,
                                   safe_speed, seen_from, turn_towards, velocity_towards)
from drone_planning.lane import Lane

DT = 0.05               # s between commands, 20 Hz
TOO_OLD = 0.5           # s, an older position or lidar scan is not used
FINAL = 0.3             # m from the goal: go straight to it and turn to the asked heading
CLOSE_ENOUGH = 0.08     # m
FACING = 0.08           # rad, about 5 degrees
GO_AGAIN = 0.15         # m of extra room needed to set off again after stopping for something
SLIDING = 0.1           # m/s, moving slower than this counts as standing still
NEAR_LANE = 0.8         # m above or below the lane that still counts as flying along the stairs
IN_THE_WAY = 'something is in the way.'
NO_ROUTE = 'there is no route.'
NEW_GOAL = 0.3          # s to wait for the route to a new goal, before stopping
PATIENCE = 2.0          # s to wait before looking around
LOOK_RATE = 0.3         # rad/s, slow, because turning can move the drone sideways
COSTLIEST = 90          # the highest value of a free square on the safety map
STEEP = 0.1             # m along, less than this counts as straight up or down


class Follower(Node):

    def __init__(self):
        super().__init__('follower')
        self.speed = self.declare_parameter('speed', 0.6).value
        self.slow_speed = self.declare_parameter('slow_speed', 0.25).value
        self.climb_speed = self.declare_parameter('climb_speed', 0.3).value
        self.acceleration = self.declare_parameter('acceleration', 0.5).value
        self.turn_rate = self.declare_parameter('turn_rate', 0.6).value
        self.look_ahead = self.declare_parameter('look_ahead', 0.6).value
        self.radius = self.declare_parameter('drone_radius', 0.39).value
        self.stop_gap = self.declare_parameter('stop_gap', 0.15).value
        self.delay = self.declare_parameter('delay', 1.2).value

        self.usual = self.declare_parameter('usual_height', 1.2).value

        self.lanes = []             # one along each marked staircase
        self.on_stairs_now = False
        self.goal = None            # (x, y, z, heading), while flying to it
        self.goal_stamp = None
        self.goal_time = 0.0
        self.path = None            # the last one from the planner
        self.final = False          # True on the last bit, after the planner has finished
        self.map = None             # the safety layers
        self.price = None           # of each square, to see which lines are clear
        self.scan = None            # (time, points seen from the drone)
        self.obstacles = np.zeros((0, 2))   # solid places that the lidar misses, on the map
        self.near = np.zeros((0, 2))        # those and the scan, seen from the drone
        self.moving = (0.0, 0.0)    # real speed, and its direction seen from the drone
        self.flying = False
        self.velocity = (0.0, 0.0, 0.0)     # last one asked for, on the map
        self.reason = None          # why it is waiting, so it is only said once
        self.waited = 0.0           # s spent waiting for the same thing

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Twist, 'cmd_vel_auto', 10)
        self.create_subscription(Path, 'path', self.on_path, kept)
        self.create_subscription(PoseStamped, 'goal', self.on_goal, 10)
        self.create_subscription(SafetyLayers, 'safety_layers', self.on_map, kept)
        self.create_subscription(Stairs, 'stairs', self.on_stairs, kept)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, 'obstacles', self.on_obstacles, kept)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(Bool, 'flying', self.on_flying, kept)
        self.create_subscription(Twist, 'cmd_vel', self.on_person, 10)
        self.create_timer(DT, self.loop)

    # ---------- inputs ----------
    def on_goal(self, msg):
        if not self.flying:
            self.get_logger().warn('Not flying. Take off, then set the goal again.')
            return
        q = msg.pose.orientation
        heading = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p = msg.pose.position
        self.goal = (p.x, p.y, p.z, heading)
        self.goal_stamp = msg.header.stamp
        self.goal_time = self.get_clock().now().nanoseconds * 1e-9
        self.final = False
        self.reason = None

    def on_path(self, msg):
        self.path = msg

    def route(self):
        """Return the route to this goal. One to an earlier goal may still have arrived last."""
        if self.path is None or self.path.header.stamp != self.goal_stamp:
            return []
        places = [pose.pose.position for pose in self.path.poses]
        return [(p.x, p.y, p.z) for p in places]

    def on_map(self, msg):
        self.map = grid.Layers(msg)
        self.price = square_prices(self.map.cost, 0.0)

    def on_scan(self, msg):
        distance = np.array(msg.ranges)
        angle = msg.angle_min + np.arange(len(distance)) * msg.angle_increment
        seen = np.isfinite(distance) & (distance > msg.range_min) & (distance < msg.range_max)
        points = np.c_[distance * np.cos(angle), distance * np.sin(angle)][seen]
        self.scan = (Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, points)

    def on_obstacles(self, msg):
        self.obstacles = grid.cloud_points(msg)[:, :2]

    def on_odom(self, msg):
        v = msg.twist.twist.linear
        self.moving = (math.hypot(v.x, v.y), math.atan2(v.y, v.x))

    def on_flying(self, msg):
        self.flying = msg.data
        if not msg.data:
            self.drop('the drone is no longer flying.')

    def on_person(self, _msg):
        self.drop('you took over. Set the goal again to carry on.')

    def drop(self, why):
        if self.goal is not None:
            self.get_logger().info(f'Stopped following the route: {why}')
            self.stop()
            self.goal = None

    # ---------- following ----------
    def loop(self):
        if self.goal is None:
            return
        reason = self.follow()
        if reason:
            self.velocity = (0.0, 0.0, 0.0)
            if reason != self.reason:
                self.waited = 0.0
                self.get_logger().warn(f'Waiting: {reason}')
            self.waited += DT
            self.pub.publish(self.look_around(reason))
        elif self.reason:
            self.get_logger().info('Carrying on.')
        self.reason = reason

    def on_stairs(self, msg):
        self.lanes = [Lane((a.x, a.y, a.z), (b.x, b.y, b.z), msg.width, msg.landing, self.usual)
                      for a, b in zip(msg.feet, msg.heads) if (a.x, a.y) != (b.x, b.y)]

    def lane_at(self, place):
        """Return the lane along the stairs that the drone is in, or None."""
        for lane in self.lanes:
            if (lane.beside([place[:2]], lane.width / 2)[0]
                    and abs(place[2] - lane.height(lane.along([place[:2]])[0][0])) < NEAR_LANE):
                return lane
        return None

    def look_around(self, reason):
        """Return a stop, or if a better map could help, one slow full turn on the spot."""
        msg = Twist()
        # But never on the stairs. The propellers once turned into the railing there.
        if (not self.on_stairs_now and reason in (NO_ROUTE, IN_THE_WAY)
                and PATIENCE < self.waited < PATIENCE + 2 * math.pi / LOOK_RATE):
            msg.angular.z = LOOK_RATE
        return msg

    def follow(self):
        """Send one command. Return why not, if it is not safe to move."""
        now = self.get_clock().now().nanoseconds * 1e-9
        try:
            found = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return 'the drone is not on the map.'
        if now - Time.from_msg(found.header.stamp).nanoseconds * 1e-9 > TOO_OLD:
            return "the drone's position is out of date."
        if self.scan is None or now - self.scan[0] > TOO_OLD:
            return 'there are no lidar scans.'
        if self.map is None:
            return 'there is no safety map.'
        t, q = found.transform.translation, found.transform.rotation
        place = (t.x, t.y, t.z)
        lane = self.lane_at(place)
        self.on_stairs_now = lane is not None
        heading = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.near = np.r_[self.scan[1], seen_from(self.obstacles, place[:2], heading)]

        route = self.route()
        target = self.goal[:3]
        to_go = math.dist(place, target)
        if to_go < FINAL and self.is_clear(place, target):
            self.final = True
        if self.final:
            face = self.goal[3]
            if to_go < CLOSE_ENOUGH and abs(math.remainder(face - heading, 2 * math.pi)) < FACING:
                self.get_logger().info('Arrived.')
                self.stop()
                self.goal = None
                return None
            if to_go < CLOSE_ENOUGH / 2:
                target = place      # near enough: only turn
        elif len(route) < 2:
            # Give the planner a moment, instead of stopping at every new goal.
            return None if now - self.goal_time < NEW_GOAL else NO_ROUTE
        else:
            target = choose_carrot(route, place, self.look_ahead, self.is_clear)
            to_go = route_length(route) - progress(route, place)
            # Going straight up or down, there is no way to face: keep the heading.
            face = (math.atan2(target[1] - place[1], target[0] - place[0])
                    if math.dist(place[:2], target[:2]) > STEEP else heading)
            if lane is not None:
                face = lane.facing(face)

        # The drone keeps sliding for a moment after it is told to turn off. So check the way
        # it is really moving, not only the way it should go.
        sliding, way = self.moving
        if sliding > SLIDING and sliding > self.speed_for(self.room(way)) + SLIDING:
            return IN_THE_WAY

        wanted = (0.0, 0.0, 0.0)
        if target != place:
            # The lidar and the obstacles are flat, so they say nothing about straight up or down.
            # There the safety layers have to be enough.
            direction = math.atan2(target[1] - place[1], target[0] - place[0])
            level = math.dist(place[:2], target[:2]) > STEEP
            room = self.room(direction - heading) if level else math.inf
            if room <= (GO_AGAIN if self.reason == IN_THE_WAY else 0.0):
                return IN_THE_WAY
            speed = min(self.speed_here(place, target), 0.8 * to_go + 0.03,
                        self.speed_for(room))
            if level and not self.final:
                # Turn first, then go: fully sideways or backwards means no forward speed.
                speed *= max(0.0, math.cos(face - heading))
            wanted = velocity_towards(place, target, speed, self.climb_speed)
        # Speed up gently, but slow down at once.
        if math.hypot(*wanted) < math.hypot(*self.velocity):
            self.velocity = wanted
        else:
            self.velocity = ramp(self.velocity, wanted, self.acceleration * DT)

        # The map's x and y, turned into the drone's forward and left.
        vx, vy, vz = self.velocity
        msg = Twist()
        msg.linear.x = vx * math.cos(heading) + vy * math.sin(heading)
        msg.linear.y = -vx * math.sin(heading) + vy * math.cos(heading)
        msg.linear.z = vz
        msg.angular.z = turn_towards(heading, face, self.turn_rate)
        self.pub.publish(msg)
        return None

    def room(self, direction):
        """Return the free distance in a direction seen from the drone, less the gap to leave."""
        return room_ahead(self.near, direction, self.radius) - self.stop_gap

    def speed_for(self, room):
        return safe_speed(room, self.acceleration, self.delay)

    def is_clear(self, a, b):
        """Return True if every square on the straight line between two places is free."""
        layers = self.map
        if layers.square(a) is None or layers.square(b) is None:
            return False
        return math.isfinite(line_price(self.price, layers.exact_square(a),
                                        layers.exact_square(b), layers.rise))

    def speed_here(self, *places):
        """Return the top speed: full in open space, slow next to a wall."""
        cost = self.map.cost
        worst = 0
        for place in places:
            square = self.map.square(place)
            value = COSTLIEST if square is None or cost[square] < 0 else int(cost[square])
            worst = max(worst, min(value, COSTLIEST))
        return self.speed - (self.speed - self.slow_speed) * worst / COSTLIEST

    def stop(self):
        self.velocity = (0.0, 0.0, 0.0)
        self.pub.publish(Twist())


def main():
    rclpy.init()
    try:
        rclpy.spin(Follower())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
