"""
Mark stairs by hand in RViz, and fly along them.

In:   add_stairs (std_srvs/Trigger), the "Add stairs" button: puts new stairs in front of the drone
      use_stairs (std_srvs/Trigger), the "Use stairs" button: flies to the other floor
      what you do with the stairs in RViz, through the interactive_markers library
      floors (drone_msgs/Floors), for the floor the drone is on
      the map -> base_link transform
Out:  stairs (drone_msgs/Stairs). They tell the safety map where it may fly from floor to floor,
      and the floor keeper how high each floor is
      goal_pose (geometry_msgs/PoseStamped), the other end of the stairs

    the ball at the bottom  drag it to the middle of the front of the first step
    the ball at the top     drag it to the middle of the edge where the last step ends. Its arrows
                            move it up or down: the height from floor to floor, not to the ceiling
    the ramp                right-click it to fly up or down, or to delete it

The ramp is as wide as the stairs are set to be, so its sides should line up with the real ones.
The drone keeps to the middle of it, and trusts you that nothing invisible is there. The sides
count as walls, so there is no need to mark a glass railing along the stairs.

The stairs are saved and read again at the next start, just like the glass. But they can then be
0.2 m off, and there is only room for half of that. So saved stairs are grey, and are not used
until you have looked: drag an end into place, or right-click the ramp and choose "They line up".
"""
import math
from pathlib import Path

from drone_msgs.msg import Floors, Stairs
from geometry_msgs.msg import Point, PoseStamped, Vector3
from interactive_markers import InteractiveMarkerServer, MenuHandler
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import (
    InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker)
import yaml

ORANGE = 1.0, 0.6, 0.1
GREY = 0.6, 0.6, 0.6     # saved ones that nobody has checked yet
CHECK = 'Drag the grey stairs into place, or right-click them and choose "They line up".'
FOOT, HEAD = 0, 1
LEAST_RISE = 1.5        # m from floor to floor
SAME = 0.5              # m, a floor's level and the end of the stairs may differ this much


def read_stairs(path):
    """Return the stairs in a file as a list of ((x, y, z), (x, y, z)). No file means none."""
    if not path.exists():
        return []
    rows = (yaml.safe_load(path.read_text()) or {}).get('stairs') or []
    return [tuple(tuple(float(v) for v in end) for end in row) for row in rows]


def write_stairs(path, stairs):
    """Save stairs. The old file is only replaced once the new one is complete."""
    path.parent.mkdir(parents=True, exist_ok=True)
    new = path.with_suffix('.new')
    rows = [[[round(v, 3) for v in end] for end in row] for row in stairs]
    new.write_text('# Stairs on the map, in metres: the foot and head of each, x, y and height.\n'
                   + yaml.safe_dump({'stairs': rows}, default_flow_style=None))
    new.replace(path)


def landing_spot(stairs, end, landing):
    """Return the x and y just past one end of the stairs, and the heading when going there."""
    (ax, ay, _), (bx, by, _) = stairs if end == HEAD else stairs[::-1]
    heading = math.atan2(by - ay, bx - ax)
    return bx + landing * math.cos(heading), by + landing * math.sin(heading), heading


class StairsMarker(Node):

    def __init__(self):
        super().__init__('stairs_marker')
        self.path = Path(self.declare_parameter('file', '~/.ros/stairs.yaml').value).expanduser()
        self.width = self.declare_parameter('width', 1.0).value
        self.length = self.declare_parameter('new_length', 3.0).value
        self.rise = self.declare_parameter('new_rise', 2.7).value
        self.landing = self.declare_parameter('landing', 0.7).value
        self.usual = self.declare_parameter('usual_height', 1.2).value
        self.stairs = dict(enumerate(read_stairs(self.path)))   # by number, which never changes
        self.next = len(self.stairs)
        self.checked = set()        # the numbers of the stairs that may be used
        self.floors = None

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.server = InteractiveMarkerServer(self, 'stairs_marker')
        self.menu = MenuHandler()
        self.menu.insert('Fly up', callback=lambda msg: self.fly(self.number_in(msg), HEAD))
        self.menu.insert('Fly down', callback=lambda msg: self.fly(self.number_in(msg), FOOT))
        self.menu.insert('They line up', callback=self.on_check)
        self.menu.insert('Delete these stairs', callback=self.on_delete)
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Stairs, 'stairs', kept)
        self.goal_pub = self.create_publisher(PoseStamped, 'goal_pose', 10)
        self.create_subscription(Floors, 'floors', self.on_floors, kept)
        self.create_service(Trigger, 'add_stairs', self.on_add)
        self.create_service(Trigger, 'use_stairs', self.on_use)
        for number in self.stairs:
            self.draw(number)
        self.server.applyChanges()
        self.publish()
        if self.stairs:
            self.get_logger().warn(
                f'{len(self.stairs)} stairs read from {self.path}, not used yet. {CHECK}')

    # ---------- flying ----------
    def on_floors(self, msg):
        self.floors = msg

    def on_use(self, _request, response):
        """Fly to the other end of the stairs from this floor: up if it can, or else down."""
        if self.floors is None or self.floors.between:
            response.message = 'Not on a floor. Right-click the stairs to choose up or down.'
            return response
        level = self.floors.levels[self.floors.number - 1]
        for end, word in ((HEAD, 'up'), (FOOT, 'down')):
            for number, stairs in self.stairs.items():
                if number in self.checked and abs(stairs[1 - end][2] - level) < SAME:
                    self.fly(number, end)
                    response.success = True
                    response.message = f'Flying {word} the stairs.'
                    return response
        response.message = ('No stairs are marked on this floor. Press "Add stairs" first.'
                            if self.checked == set(self.stairs) else CHECK)
        return response

    def fly(self, number, end):
        if number not in self.checked:
            self.get_logger().warn(CHECK)
            return
        x, y, heading = landing_spot(self.stairs[number], end, self.landing)
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position = Point(x=x, y=y, z=self.stairs[number][end][2] + self.usual)
        goal.pose.orientation.z = math.sin(heading / 2)
        goal.pose.orientation.w = math.cos(heading / 2)
        self.get_logger().info('Flying up the stairs.' if end == HEAD
                               else 'Flying down the stairs.')
        self.goal_pub.publish(goal)

    # ---------- changes ----------
    @staticmethod
    def number_in(msg):
        return int(msg.marker_name.split()[1])

    def on_add(self, _request, response):
        try:
            found = self.tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            response.message = 'The drone is not on the map yet. Take off first.'
            return response
        if self.floors is None or self.floors.between:
            response.message = 'Fly to the floor where the stairs begin first.'
            return response
        t, q = found.translation, found.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        level = self.floors.levels[self.floors.number - 1]
        ends = [(t.x + away * math.cos(yaw), t.y + away * math.sin(yaw), z) for away, z in
                ((1.0, level), (1.0 + self.length, level + self.rise))]
        self.stairs[self.next] = tuple(ends)
        self.checked.add(self.next)
        self.draw(self.next)
        self.next += 1
        self.changed()
        response.success = True
        response.message = 'Stairs added. Drag the ball at each end into place.'
        return response

    def on_drag(self, msg):
        """Move one end. Only once it is let go, so the drone never sees it half-way."""
        if msg.event_type != InteractiveMarkerFeedback.MOUSE_UP:
            return
        number, end = self.number_in(msg), int(msg.marker_name.split()[2])
        if number not in self.stairs:
            return
        ends = list(self.stairs[number])
        p, z = msg.pose.position, ends[end][2]
        if end == HEAD:
            z = max(p.z, ends[FOOT][2] + LEAST_RISE)
        ends[end] = (p.x, p.y, z)
        self.stairs[number] = tuple(ends)
        self.checked.add(number)
        self.draw(number)
        self.changed()

    def on_check(self, msg):
        number = self.number_in(msg)
        if number in self.stairs:
            self.checked.add(number)
            self.draw(number)
            self.changed()

    def on_delete(self, msg):
        number = self.number_in(msg)
        if self.stairs.pop(number, None) is None:
            return
        self.checked.discard(number)
        for name in (f'ramp {number}', f'end {number} 0', f'end {number} 1'):
            self.server.erase(name)
        self.changed()

    def changed(self):
        self.server.applyChanges()
        write_stairs(self.path, self.stairs.values())
        self.publish()

    def publish(self):
        msg = Stairs(width=self.width, landing=self.landing)
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for foot, head in (self.stairs[number] for number in sorted(self.checked)):
            msg.feet.append(Point(x=foot[0], y=foot[1], z=foot[2]))
            msg.heads.append(Point(x=head[0], y=head[1], z=head[2]))
        self.pub.publish(msg)

    # ---------- drawing ----------
    def draw(self, number):
        """Show the stairs as a ramp, with a ball to drag at each end."""
        foot, head = self.stairs[number]
        turn = math.atan2(head[1] - foot[1], head[0] - foot[0])
        aside = -math.sin(turn) * self.width / 2, math.cos(turn) * self.width / 2
        a, b, c, d = (Point(x=x + side * aside[0], y=y + side * aside[1], z=z)
                      for (x, y, z), side in ((foot, 1), (foot, -1), (head, -1), (head, 1)))
        # Both sides, or else it cannot be seen from below.
        colour = ORANGE if number in self.checked else GREY
        sheet = self.shape(Marker.TRIANGLE_LIST, colour, 0.35, 1.0)
        sheet.points = [a, b, c, a, c, d, c, b, a, d, c, a]
        ramp = InteractiveMarker(
            name=f'ramp {number}', scale=1.0, description=f'{head[2] - foot[2]:.2f} m up')
        ramp.controls = [InteractiveMarkerControl(
            name='menu', interaction_mode=InteractiveMarkerControl.MENU, always_visible=True,
            markers=[sheet])]
        self.insert(ramp)
        self.menu.apply(self.server, ramp.name)

        for i, (x, y, z) in enumerate((foot, head)):
            end = InteractiveMarker(name=f'end {number} {i}', scale=0.6)
            end.pose.position = Point(x=x, y=y, z=z)
            across = self.control('move', InteractiveMarkerControl.MOVE_PLANE)
            across.markers = [self.shape(Marker.SPHERE, colour, 1.0, 0.25)]
            across.always_visible = True
            end.controls = [across]
            if i == HEAD:
                end.controls.append(self.control('height', InteractiveMarkerControl.MOVE_AXIS))
            self.insert(end, self.on_drag)

    def insert(self, marker, callback=None):
        marker.header.frame_id = 'map'
        self.server.insert(marker, feedback_callback=callback)

    @staticmethod
    def control(name, mode):
        control = InteractiveMarkerControl(name=name, interaction_mode=mode)
        # RViz uses the control's own x axis. This turns that to point up.
        control.orientation.w = control.orientation.y = math.sqrt(0.5)
        return control

    @staticmethod
    def shape(kind, colour, alpha, size):
        marker = Marker(type=kind, scale=Vector3(x=size, y=size, z=size))
        marker.color.r, marker.color.g, marker.color.b = colour
        marker.color.a = alpha
        return marker


def main():
    rclpy.init()
    try:
        rclpy.spin(StairsMarker())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
