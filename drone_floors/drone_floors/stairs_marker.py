"""
Mark stairs in RViz, and fly along them. You put a ramp roughly there, and it finds the steps.

In:   add_stairs (std_srvs/Trigger), the "Add stairs" button: puts new stairs in front of the drone
      use_stairs (std_srvs/Trigger), the "Use stairs" button: flies to the other floor
      what you do with the stairs in RViz, through the interactive_markers library
      floors (drone_msgs/Floors), for the floor the drone is on
      voxel_grid (drone_msgs/VoxelGrid), the 3D map, to find the steps in. That is in steps.py
      the map -> base_link transform
Out:  stairs (drone_msgs/Stairs). They tell the safety map where it may fly from floor to floor,
      and the floor keeper how high each floor is
      goal_pose (geometry_msgs/PoseStamped), the other end of the stairs

    the ball at each end    drag it, to put the ramp roughly over the stairs. Once it is let go,
                            the ramp jumps onto the steps by itself
    the arrows at the top   the height from floor to floor, not to the ceiling
    the ramp                right-click it to fly up or down, or to delete it

A grey ramp is not used: its steps have not been found yet. It keeps trying while the drone looks
around, and turns orange when they are. Saved stairs start grey too, because the map can be 0.2 m
off from last time, and there is only 0.1 m of room at each side.

For stairs that it cannot find, there is "Use it as drawn" in the menu. Then the drone trusts you.
The sides count as walls, so there is no need to mark a glass railing along the stairs.
"""
import math
from pathlib import Path

from drone_msgs.msg import Floors, Stairs, VoxelGrid
from geometry_msgs.msg import Point, PoseStamped, Vector3
from interactive_markers import InteractiveMarkerServer, MenuHandler
import numpy as np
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

from drone_floors.steps import find_steps

ORANGE = 1.0, 0.6, 0.1
GREY = 0.6, 0.6, 0.6     # its steps have not been found yet
HELP = 'Turn the drone so that it sees the stairs, or drag the ramp roughly over them.'
LIFT = 0.15             # m that the ramp is drawn above the steps, or the 3D map would hide it
POLE = 1.0              # m, the ball to drag is on a pole, for the same reason
SAME_STAIRS = 2.0       # m, "Add stairs" this close to others moves those, instead of adding more
NARROWER = 0.2          # m that the steps may look narrower than they are set to be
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


def solid_points(msg):
    """Return the middles of all solid cubes in a VoxelGrid message, as rows."""
    shape = tuple(msg.shape)
    solid = np.unpackbits(np.array(msg.solid, np.uint8), count=math.prod(shape)).reshape(shape)
    return ((np.argwhere(solid) + 0.5) * msg.size
            + (msg.corner.x, msg.corner.y, msg.corner.z))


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
        self.feet = self.declare_parameter('drone_below', 0.24).value
        self.checked = set()        # the numbers of the stairs that may be used
        self.drawn = set()          # those that are used as drawn, without finding their steps
        self.steps = {}             # how many steps each has, once found
        self.why_not = {}           # why the steps of the others were not found
        self.grid = None            # the newest 3D map
        self.floors = None

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.server = InteractiveMarkerServer(self, 'stairs_marker')
        self.menu = MenuHandler()
        self.menu.insert('Fly up', callback=lambda msg: self.fly(self.number_in(msg), HEAD))
        self.menu.insert('Fly down', callback=lambda msg: self.fly(self.number_in(msg), FOOT))
        self.menu.insert('Use it as drawn', callback=self.on_as_drawn)
        self.menu.insert('Delete these stairs', callback=self.on_delete)
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Stairs, 'stairs', kept)
        self.goal_pub = self.create_publisher(PoseStamped, 'goal_pose', 10)
        self.create_subscription(Floors, 'floors', self.on_floors, kept)
        self.create_subscription(VoxelGrid, 'voxel_grid', self.on_grid, kept)
        self.create_service(Trigger, 'add_stairs', self.on_add)
        self.create_service(Trigger, 'use_stairs', self.on_use)
        for number in self.stairs:
            self.draw(number)
        self.server.applyChanges()
        self.publish()
        if self.stairs:
            self.get_logger().warn(
                f'{len(self.stairs)} stairs read from {self.path}. They are used once the drone '
                'has seen their steps.')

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
        waiting = [n for n in self.stairs if n not in self.checked]
        response.message = (self.not_yet(waiting[0]) if waiting else
                            'No stairs are marked on this floor. Press "Add stairs" first.')
        return response

    def fly(self, number, end):
        if number not in self.checked:
            self.get_logger().warn(self.not_yet(number))
            return
        if self.floors is not None and not self.floors.between:
            self.line_up(number)        # the map may have moved a little since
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

    # ---------- finding the steps ----------
    def on_grid(self, msg):
        self.grid = msg
        for number in self.stairs:
            if number not in self.checked:
                self.line_up(number)

    def line_up(self, number):
        """Put the ramp on the steps in the 3D map. Return True if they were found."""
        if self.grid is None or number in self.drawn:
            return False
        found = find_steps(solid_points(self.grid), self.grid.size, *self.stairs[number],
                           self.width, self.feet)
        if not isinstance(found, str) and found.width < self.width - NARROWER:
            found = f'the steps look {found.width:.2f} m wide, but width is set to {self.width}.'
        if isinstance(found, str):
            self.why_not[number] = found
            return False
        if number not in self.checked:
            self.get_logger().info(f'Found {found.count} steps. The ramp is on them now.')
        self.checked.add(number)
        self.steps[number] = found.count
        self.stairs[number] = (tuple(float(v) for v in found.foot),
                               tuple(float(v) for v in found.head))
        self.draw(number)
        self.changed()
        return True

    def not_yet(self, number):
        return f'Not used yet: {self.why_not.get(number, "there is no 3D map yet.")} {HELP}'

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
        number = next((n for n, (foot, _) in self.stairs.items()
                       if math.dist(foot, ends[FOOT]) < SAME_STAIRS), self.next)
        self.next = max(self.next, number + 1)
        self.place(number, ends)
        response.success = True
        response.message = ('Stairs found. Check the orange ramp, then press "Use stairs".'
                            if number in self.checked else self.not_yet(number))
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
        self.place(number, ends)
        if number not in self.checked:
            self.get_logger().warn(self.not_yet(number))

    def place(self, number, ends):
        """Put stairs roughly somewhere, and then onto the steps there if those can be found."""
        self.stairs[number] = tuple(ends)
        self.steps.pop(number, None)
        self.checked.discard(number)
        self.drawn.discard(number)
        if not self.line_up(number):
            self.draw(number)
            self.changed()

    def on_as_drawn(self, msg):
        number = self.number_in(msg)
        if number in self.stairs:
            self.checked.add(number)
            self.drawn.add(number)
            self.draw(number)
            self.changed()

    def on_delete(self, msg):
        number = self.number_in(msg)
        if self.stairs.pop(number, None) is None:
            return
        self.checked.discard(number)
        self.drawn.discard(number)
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
        for number in sorted(self.checked):
            foot, head = self.stairs[number]
            msg.steps.append(self.steps.get(number, 0))
            msg.feet.append(Point(x=foot[0], y=foot[1], z=foot[2]))
            msg.heads.append(Point(x=head[0], y=head[1], z=head[2]))
        self.pub.publish(msg)

    # ---------- drawing ----------
    def draw(self, number):
        """Show the stairs as a ramp, with a ball on a pole to drag at each end."""
        foot, head = self.stairs[number]
        turn = math.atan2(head[1] - foot[1], head[0] - foot[0])
        aside = -math.sin(turn) * self.width / 2, math.cos(turn) * self.width / 2
        a, b, c, d = (Point(x=x + side * aside[0], y=y + side * aside[1], z=z + LIFT)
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
            ball = self.shape(Marker.SPHERE, colour, 1.0, 0.25)
            pole = self.shape(Marker.CYLINDER, colour, 1.0, 0.04)
            label = self.shape(Marker.TEXT_VIEW_FACING, colour, 1.0, 0.2)
            pole.scale.z, label.text = POLE, 'top' if i == HEAD else 'bottom'
            ball.pose.position.z, pole.pose.position.z = POLE, POLE / 2
            label.pose.position.z = POLE + 0.3
            across.markers = [ball, pole, label]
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
