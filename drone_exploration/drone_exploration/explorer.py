"""
Explore the house: pick a goal, let the planner and follower fly there, and repeat.

First the rooms: it flies to the edges of the lidar's map, at one height, until the whole floor has
been seen. Then the gaps: it looks from any height at what the camera has missed so far. It stays
on the floor it is on.

In:   explore (std_srvs/Trigger), to start. The drone must be flying
      map and safety_map (nav_msgs/OccupancyGrid)
      safety_layers (drone_msgs/SafetyLayers) and voxel_grid (drone_msgs/VoxelGrid). Without
      these two it only explores the rooms
      glass (drone_msgs/Glass), marked by hand. What is behind it is not explored
      floors (drone_msgs/Floors), for the floor the drone is on
      flying (std_msgs/Bool), and the map -> base_link transform
      cmd_vel (geometry_msgs/Twist), what a person sends. Any message here stops exploring
Out:  goal_pose (geometry_msgs/PoseStamped), the same topic as RViz's "2D Goal Pose" button. A
      goal from anyone else also stops exploring
      edges (visualization_msgs/MarkerArray), what is left to explore, for RViz

The choosing is explained in edges.py and gaps.py. When nothing is left, the
drone flies back to where it started exploring.
"""
from collections import deque
import math
import time

from drone_msgs.msg import Floors, Glass, SafetyLayers, VoxelGrid
from drone_planning import grid
from drone_planning.astar import costs_from, nearest_free, square_prices
from drone_planning.cubes import Cubes
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from drone_exploration.edges import Edge, find_edges, leave_out_near_glass
from drone_exploration.edges import leave_out_other_side, rank_edges, still_there, WALL
from drone_exploration.gaps import best_view, Camera, find_gaps, group

UNSEEN = -1
ARRIVED = 0.3           # m from the goal
MOVED = 0.2             # m, less than this counts as standing still
FACING = 0.15           # rad, close enough to facing what it wants to see
BLOCK = 4               # cubes along the side of a block of gaps
SAME = 0.5              # m, an edge this close to one it gave up on is the same one


class Explorer(Node):

    def __init__(self):
        super().__init__('explorer')
        self.shortest = self.declare_parameter('shortest_edge', 0.3).value
        self.longest = self.declare_parameter('longest_edge', 1.5).value
        self.near = self.declare_parameter('near_cost', 2.0).value
        self.reach = self.declare_parameter('view_distance', 3.0).value
        self.wall_penalty = self.declare_parameter('wall_penalty', 4.0).value
        self.glass_strip = self.declare_parameter('glass_strip', 0.8).value
        self.escape = self.declare_parameter('escape_distance', 0.5).value
        self.patience = self.declare_parameter('patience', 10.0).value

        self.height = self.declare_parameter('height', 1.2).value

        self.fill_gaps = self.declare_parameter('fill_gaps', True).value
        self.top = self.declare_parameter('gap_top', 2.2).value
        self.bottom = self.declare_parameter('gap_bottom', -0.15).value
        self.fewest = self.declare_parameter('fewest_gaps', 200).value
        self.patch = self.declare_parameter('smallest_patch', 20).value
        self.near_gap = self.declare_parameter('near_cost_gaps', 3.0).value
        self.climb_price = self.declare_parameter('climb_price', 2.0).value
        self.spacing = self.declare_parameter('spot_spacing', 0.4).value
        self.look_time = self.declare_parameter('look_time', 1.0).value
        self.camera = Camera(
            math.radians(self.declare_parameter('camera_half_width', 33.0).value),
            math.radians(self.declare_parameter('camera_half_height', 26.0).value),
            self.declare_parameter('camera_nearest', 0.45).value,
            self.declare_parameter('camera_farthest', 3.5).value)

        self.exploring = False
        self.flying = False
        self.floor = 1              # the drone is on, and how high that is
        self.level = 0.0
        self.between = False
        self.home = None            # where exploring started, on the map
        self.began = 0.0
        self.map = None             # the newest one from SLAM
        self.edge = None            # the one the drone is flying to, in metres
        self.sent = deque(maxlen=10)    # the last goals this node sent. It hears them too
        self.given_up = []          # middles of edges it could not look past
        self.layers = None
        self.cubes = None
        self.glass = None
        self.view = None            # the View of gaps the drone is flying to
        self.hoped = None           # numbers of the gaps it should show, see gap_numbers()
        self.looking_since = None
        self.looked = np.zeros(0, int)      # gaps it already looked at, but could not see
        self.views = 0
        self.still_since = 0.0      # when the drone last got anywhere
        self.still_at = (0.0, 0.0, 0.0)
        self.now_height = 0.0       # the drone's, set by place()
        self.now_heading = 0.0

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goal_pub = self.create_publisher(PoseStamped, 'goal_pose', 10)
        self.edge_pub = self.create_publisher(MarkerArray, 'edges', kept)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, kept)
        self.create_subscription(OccupancyGrid, 'safety_map', self.on_safety_map, kept)
        self.create_subscription(SafetyLayers, 'safety_layers', self.on_layers, kept)
        self.create_subscription(Floors, 'floors', self.on_floors, kept)
        self.create_subscription(Glass, 'glass', self.on_glass, kept)
        self.create_subscription(VoxelGrid, 'voxel_grid', self.on_voxels, kept)
        self.create_subscription(Bool, 'flying', self.on_flying, kept)
        self.create_subscription(Twist, 'cmd_vel', self.on_person, 10)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 10)
        self.create_service(Trigger, 'explore', self.on_explore)

    # ---------- starting and stopping ----------
    def on_explore(self, _request, response):
        place = self.place()
        response.success = False
        if self.exploring:
            response.message = 'Already exploring.'
        elif not self.flying:
            response.message = 'Not flying. Take off first.'
        elif self.between:
            response.message = 'On the stairs. Fly to a floor first.'
        elif place is None:
            response.message = 'The drone is not on the map yet.'
        else:
            self.exploring = True
            self.home = place
            self.began = self.now()
            self.edge = None
            self.given_up = []
            self.view = None
            self.looked = np.zeros(0, int)
            self.views = 0
            response.success = True
            response.message = 'Exploring. Set a goal or land to stop.'
            self.get_logger().info('Exploring.')
        return response

    def on_flying(self, msg):
        self.flying = msg.data
        if not msg.data:
            self.stop('the drone is no longer flying.')

    def on_person(self, _msg):
        self.stop('you took over.')

    def on_goal(self, msg):
        if msg not in self.sent:
            self.stop('someone else set a goal.')

    def stop(self, why):
        if self.exploring:
            self.exploring = False
            self.show([])
            self.get_logger().info(f'Stopped exploring: {why}')

    # ---------- choosing ----------
    def on_map(self, msg):
        self.map = msg

    def on_layers(self, msg):
        self.layers = grid.Layers(msg)
        if self.exploring and self.view is not None:
            self.check_view()

    def on_floors(self, msg):
        level = msg.levels[msg.number - 1]
        if (msg.number, level) != (self.floor, self.level):
            self.stop('this is another floor.')
        self.floor, self.level, self.between = msg.number, level, msg.between

    def on_glass(self, msg):
        self.glass = msg

    def on_voxels(self, msg):
        self.cubes = Cubes(msg)

    def on_safety_map(self, msg):
        """Check the goal against every new map, and pick a new one if needed."""
        # Only use the safety map with the map it was made from.
        if self.view is not None:
            return                  # check_view() decides when to go on
        if not self.exploring or self.map is None or msg.header.stamp != self.map.header.stamp:
            return
        place = self.place()
        if place is None:
            return
        info = msg.info
        cost = grid.values(msg)
        seen = grid.values(self.map)
        seen[(seen == UNSEEN) & (cost != UNSEEN)] = 0       # gaps between lidar beams
        price = square_prices(cost, self.wall_penalty)
        # The explorer only looks at the usual height: a stack of one map.
        start = nearest_free(price[None], (0, *grid.exact_square(info, place)),
                             self.escape / info.resolution, rise=1)
        if start is None:
            return                  # too close to something: the follower deals with that
        start = start[1:]
        size = info.resolution
        glass = np.zeros(seen.shape, int)
        grid.add_glass(glass, info, self.glass, self.level)
        seen[glass > 0] = 100
        leave_out_near_glass(seen, glass > 0, self.glass_strip / size)
        leave_out_other_side(seen, start)
        edges = [e for e in rank_edges(seen, price, start, self.shortest / size,
                                       self.longest / size, self.reach / size, self.near / size)
                 if not self.gave_up_on(grid.middle(info, e.middle))]
        self.show([[grid.middle(info, s) for s in e.squares] for e in edges])

        if self.edge is not None:
            # Waiting longer does not help once it is there and still cannot see past the edge.
            there = math.dist(place, self.edge.view) < ARRIVED
            if self.now() - self.still_since > self.patience / (2 if there else 1):
                x, y = self.edge.middle
                self.get_logger().warn(f'Giving up on the edge at {x:.1f}, {y:.1f}.')
                self.given_up.append(self.edge.middle)
            else:
                old = Edge([grid.square(info, p) for p in self.edge.squares], None)
                left = [e for e in edges if still_there(old, [e])]
                view = grid.square(info, self.edge.view)
                blocked = view is None or not math.isfinite(price[view])
                if left and not blocked and not self.can_get_closer(left[0], info, place):
                    return          # keep going: do not change its mind on the way
                edges = left or edges
        edges = [e for e in edges if not self.gave_up_on(grid.middle(info, e.middle))]
        if edges:
            self.go_to(edges[0], info, place)
        elif not self.go_and_look(seen, info, place):
            self.finish(seen, size)

    def can_get_closer(self, edge, info, place):
        """Return True if the drone is where it was sent, but could now look from closer."""
        return (math.dist(place, self.edge.view) < ARRIVED
                and math.dist(place, grid.middle(info, edge.view)) > ARRIVED)

    def gave_up_on(self, middle):
        return any(math.dist(middle, other) < SAME for other in self.given_up)

    def go_to(self, edge, info, place):
        """Set the place to look past an edge from as the goal, facing the edge."""
        # Keep it in metres, because the squares get other numbers when the map grows.
        self.edge = Edge([grid.middle(info, s) for s in edge.squares],
                         grid.middle(info, edge.middle), grid.middle(info, edge.view))
        self.still_since = self.now()
        x, y = self.edge.view
        self.get_logger().info(f'Going to {x:.1f}, {y:.1f} to look past an edge of '
                               f'{len(edge.squares) * info.resolution:.1f} m.')
        self.send((x, y), math.atan2(self.edge.middle[1] - y, self.edge.middle[0] - x))

    def finish(self, seen, size):
        """Fly back to the start. Nothing is left that the drone can get to."""
        self.exploring = False
        self.show([])
        area = ((seen >= 0) & (seen < WALL)).sum() * size**2
        left = len(find_edges(seen, self.shortest / size, self.longest / size))
        self.get_logger().info(
            f'Finished: {area:.0f} m2 of floor seen in {self.now() - self.began:.0f} s'
            + (f', but {left} edges were out of reach' if left else '')
            + (f', and {self.views} looks at gaps' if self.views else '') + '. Flying back.')
        self.send(self.home, 0.0)

    # ---------- gaps in the 3D map ----------
    def find_gaps(self, seen, info):
        """Return the gaps over floor that has been seen, as numbers of cubes along x, y and z."""
        cubes = self.cubes
        nx, ny, nz = cubes.solid.shape
        x, y, z = (corner + (np.arange(n) + 0.5) * cubes.size for corner, n in
                   zip((cubes.corner.x, cubes.corner.y, cubes.corner.z), (nx, ny, nz)))
        rows, columns = (np.floor((v - origin) / info.resolution).astype(int) for v, origin in
                         ((y, info.origin.position.y), (x, info.origin.position.x)))
        floor = np.pad((seen >= 0) & (seen < WALL), 1)      # off the map there is no floor
        over_floor = floor[np.clip(rows, -1, info.height) + 1][
            :, np.clip(columns, -1, info.width) + 1].T
        inside = over_floor[:, :, None] & (
            z > self.level + self.bottom) & (z < self.level + self.top)
        return find_gaps(cubes.solid, cubes.free, inside, self.patch)

    def gap_numbers(self, gaps):
        """
        Return one number for each gap, which stays the same when the 3D map grows.

        Counted from the middle of the map, and with room for 100 m in each direction.
        """
        cubes = self.cubes
        first = np.rint(np.array([cubes.corner.x, cubes.corner.y, cubes.corner.z]) / cubes.size)
        x, y, z = (gaps + first.astype(int) + 2048).T
        return (x * 4096 + y) * 4096 + z

    def go_and_look(self, seen, info, place):
        """Set off to the view that shows the most gaps for its cost. Return False if none do."""
        if not self.fill_gaps or self.cubes is None or self.layers is None:
            return False
        began = time.monotonic()
        self.edge = None
        layers, cubes = self.layers, self.cubes
        size = layers.info.resolution
        gaps = self.find_gaps(seen, info)
        numbers = self.gap_numbers(gaps)
        new = ~np.isin(numbers, self.looked)
        gaps, numbers = gaps[new], numbers[new]
        members, counts, block = group(gaps, BLOCK)
        corner = np.array([cubes.corner.x, cubes.corner.y, cubes.corner.z])
        points = corner + (members + 0.5) * cubes.size

        price = square_prices(layers.cost, self.wall_penalty)
        heights = layers.lowest + np.arange(len(price)) * layers.spacing - self.level
        price[(heights < 0) | (heights > self.top)] = np.inf        # stay on this floor
        start = nearest_free(price, layers.exact_square((*place, self.now_height)),
                             self.escape / size, layers.rise)
        if start is None:
            return True             # too close to something: try again on the next map
        costs = costs_from(price, start, layers.rise * self.climb_price)
        step = max(1, round(self.spacing / size))
        some = np.zeros(costs.shape, bool)
        some[:, ::step, ::step] = True
        some[start] = True
        squares = np.argwhere(np.isfinite(costs) & some)
        spots = np.array([layers.middle(s) for s in squares])
        view = best_view(cubes.free, corner, cubes.size, points, counts, spots,
                         costs[tuple(squares.T)] * size, self.camera, self.near_gap, self.fewest)
        if view is None:
            return False
        if self.views == 0:
            self.get_logger().info(f'All rooms seen after {self.now() - self.began:.0f} s. '
                                   'Now looking at what the camera missed.')
        self.views += 1
        self.view, self.looking_since = view, None
        self.hoped = numbers[np.isin(block, view.blocks)]
        self.still_since = self.now()
        x, y, z = view.place
        self.get_logger().info(f'Going to {x:.1f}, {y:.1f}, {z:.1f} m high, to look at '
                               f'{view.gaps} gaps of {len(gaps)}. '
                               f'Chosen in {time.monotonic() - began:.1f} s.')
        self.show_view(points)
        self.send((x, y), view.heading, z)
        return True

    def check_view(self):
        """Go on to the next view once this one has been looked at, or cannot be reached."""
        place = self.place()
        if place is None:
            return
        view, turn = self.view, math.remainder(self.view.heading - self.now_heading, 2 * math.pi)
        there = math.dist((*place, self.now_height), view.place) < ARRIVED and abs(turn) < FACING
        if there:
            self.looking_since = self.looking_since or self.now()
            done = self.now() - self.looking_since > self.look_time
        else:
            square = self.layers.square(view.place)
            blocked = square is None or self.layers.cost[square] < 0 \
                or self.layers.cost[square] >= 100
            done = blocked or self.now() - self.still_since > self.patience
            if done:
                self.get_logger().warn('Giving up on this view.')
        if done:
            # Whatever is still a gap cannot be seen from there after all. Do not try it again.
            self.looked = np.union1d(self.looked, self.hoped)
            self.view = None
        elif not there and self.seen_already():
            self.view = None

    def seen_already(self):
        """Return True if the camera saw most of what it was sent for on the way there."""
        cubes = self.cubes
        first = np.rint(np.array([cubes.corner.x, cubes.corner.y, cubes.corner.z]) / cubes.size)
        n = self.hoped              # undo gap_numbers()
        at = np.stack([n // 4096**2, n // 4096 % 4096, n % 4096], axis=1)
        at = tuple((at - 2048 - first.astype(int)).T)
        return (cubes.free[at] | cubes.solid[at]).mean() > 0.8

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def place(self):
        """Return where the drone is on the map, and note if it is getting anywhere."""
        try:
            found = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        t, q = found.transform.translation, found.transform.rotation
        place = (t.x, t.y)
        heading = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.now_height, self.now_heading = t.z, heading
        here = (*place, t.z)
        if math.dist(here, self.still_at) > MOVED:      # turning about does not count
            self.still_since, self.still_at = self.now(), here
        return place

    def send(self, place, heading, height=None):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = place
        msg.pose.position.z = height or self.level + self.height
        msg.pose.orientation.z = math.sin(heading / 2)
        msg.pose.orientation.w = math.cos(heading / 2)
        self.sent.append(msg)
        self.goal_pub.publish(msg)

    def show(self, edges):
        """Draw the edges in RViz, the best one in orange and the others in yellow."""
        markers = [Marker(action=Marker.DELETEALL)]
        for i, edge in enumerate(edges):
            marker = Marker(ns='edges', id=i, type=Marker.POINTS)
            marker.header.frame_id = 'map'
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = 0.08
            marker.color.r, marker.color.a = 1.0, 1.0
            marker.color.g = 0.9 if i else 0.5
            marker.points = [Point(x=x, y=y, z=self.level + 0.03) for x, y in edge]
            markers.append(marker)
        self.edge_pub.publish(MarkerArray(markers=markers))

    def show_view(self, gaps):
        """Draw the gaps in RViz in purple, and the view it chose as an orange arrow."""
        dots = Marker(ns='gaps', type=Marker.POINTS)
        dots.scale.x = dots.scale.y = 0.06
        dots.color.r, dots.color.g, dots.color.b, dots.color.a = 0.8, 0.3, 1.0, 1.0
        dots.points = [Point(x=x, y=y, z=z) for x, y, z in gaps.tolist()]
        arrow = Marker(ns='view', type=Marker.ARROW)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.6, 0.08, 0.08
        arrow.color.r, arrow.color.g, arrow.color.a = 1.0, 0.5, 1.0
        p = arrow.pose
        p.position.x, p.position.y, p.position.z = self.view.place
        p.orientation.z = math.sin(self.view.heading / 2)
        p.orientation.w = math.cos(self.view.heading / 2)
        dots.header.frame_id = arrow.header.frame_id = 'map'
        self.edge_pub.publish(MarkerArray(
            markers=[Marker(action=Marker.DELETEALL), dots, arrow]))


def main():
    rclpy.init()
    try:
        rclpy.spin(Explorer())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
