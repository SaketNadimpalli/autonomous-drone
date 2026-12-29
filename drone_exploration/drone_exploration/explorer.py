"""
Explore the house: pick a goal, let the planner and follower fly there, and repeat.

In:   explore (std_srvs/Trigger), to start. The drone must be flying
      map and safety_map (nav_msgs/OccupancyGrid)
      flying (std_msgs/Bool), and the map -> base_footprint transform
      cmd_vel (geometry_msgs/Twist), what a person sends. Any message here stops exploring
Out:  goal_pose (geometry_msgs/PoseStamped), the same topic as RViz's "2D Goal Pose" button. A
      goal from anyone else also stops exploring
      edges (visualization_msgs/MarkerArray), what is left to explore, for RViz

The choosing is explained in edges.py. When nothing is left, the drone flies back to where it
started exploring.
"""
import math

from drone_planning import grid
from drone_planning.astar import nearest_free, square_prices
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from drone_exploration.edges import Edge, find_edges, rank_edges, still_there, WALL

UNSEEN = -1
ARRIVED = 0.3           # m from the goal
MOVED = 0.2             # m, less than this counts as standing still
SAME = 0.5              # m, an edge this close to one it gave up on is the same one


class Explorer(Node):

    def __init__(self):
        super().__init__('explorer')
        self.shortest = self.declare_parameter('shortest_edge', 0.3).value
        self.longest = self.declare_parameter('longest_edge', 1.5).value
        self.near = self.declare_parameter('near_cost', 2.0).value
        self.reach = self.declare_parameter('view_distance', 3.0).value
        self.wall_penalty = self.declare_parameter('wall_penalty', 4.0).value
        self.escape = self.declare_parameter('escape_distance', 0.5).value
        self.patience = self.declare_parameter('patience', 10.0).value

        self.height = self.declare_parameter('height', 1.2).value

        self.exploring = False
        self.flying = False
        self.home = None            # where exploring started, on the map
        self.began = 0.0
        self.map = None             # the newest one from SLAM
        self.edge = None            # the one the drone is flying to, in metres
        self.sent = None            # the last goal message this node sent
        self.given_up = []          # middles of edges it could not look past
        self.still_since = 0.0      # when the drone last got anywhere
        self.still_at = (0.0, 0.0)

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goal_pub = self.create_publisher(PoseStamped, 'goal_pose', 10)
        self.edge_pub = self.create_publisher(MarkerArray, 'edges', kept)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, kept)
        self.create_subscription(OccupancyGrid, 'safety_map', self.on_safety_map, kept)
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
        elif place is None:
            response.message = 'The drone is not on the map yet.'
        else:
            self.exploring = True
            self.home = place
            self.began = self.now()
            self.edge = None
            self.given_up = []
            response.success = True
            response.message = 'Exploring. Press any key in the keyboard terminal to stop.'
            self.get_logger().info('Exploring.')
        return response

    def on_flying(self, msg):
        self.flying = msg.data
        if not msg.data:
            self.stop('the drone is no longer flying.')

    def on_person(self, _msg):
        self.stop('you took over.')

    def on_goal(self, msg):
        if msg != self.sent:
            self.stop('someone else set a goal.')

    def stop(self, why):
        if self.exploring:
            self.exploring = False
            self.show([])
            self.get_logger().info(f'Stopped exploring: {why}')

    # ---------- choosing ----------
    def on_map(self, msg):
        self.map = msg

    def on_safety_map(self, msg):
        """Check the goal against every new map, and pick a new one if needed."""
        # Only use the safety map with the map it was made from.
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
        edges = [e for e in rank_edges(seen, price, start, self.shortest / size,
                                       self.longest / size, self.reach / size, self.near / size)
                 if not self.gave_up_on(grid.middle(info, e.middle))]
        self.show([[grid.middle(info, s) for s in e.squares] for e in edges])

        if self.edge is not None:
            if self.now() - self.still_since > self.patience:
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
        else:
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
        self.still_since, self.still_at = self.now(), place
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
            + (f', but {left} edges were out of reach' if left else '') + '. Flying back.')
        self.send(self.home, 0.0)

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def place(self):
        """Return where the drone is on the map, and note if it is getting anywhere."""
        try:
            found = self.tf.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        place = (found.transform.translation.x, found.transform.translation.y)
        if math.dist(place, self.still_at) > MOVED:
            self.still_since, self.still_at = self.now(), place
        return place

    def send(self, place, heading):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = place
        msg.pose.position.z = self.height
        msg.pose.orientation.z = math.sin(heading / 2)
        msg.pose.orientation.w = math.cos(heading / 2)
        self.sent = msg             # so that it knows its own goal when it hears it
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
            marker.points = [Point(x=x, y=y, z=0.03) for x, y in edge]
            markers.append(marker)
        self.edge_pub.publish(MarkerArray(markers=markers))


def main():
    rclpy.init()
    try:
        rclpy.spin(Explorer())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
