"""
Mark glass by hand in RViz, because the lidar and the depth camera look straight through it.

In:   add_glass (std_srvs/Trigger), the "Add glass" button: puts a new pane in front of the drone
      what you do with the panes in RViz, through the interactive_markers library
      floors (drone_msgs/Floors), for the floor the drone is on. A new pane belongs to that floor
      the map -> base_link transform
Out:  glass (drone_msgs/Glass), all panes. The safety map and the explorer treat them as walls

    the balls at the top   drag them to where the glass begins and ends
    the pane               right-click it to delete it

The panes are saved in a file after every change, and read again at the next start. They are
places on the map, and the map starts where the drone takes off. So they only fit if the drone
starts from the same place, facing the same way.
"""
import math
from pathlib import Path

from drone_msgs.msg import Floors, Glass
from geometry_msgs.msg import Point, Pose, Vector3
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

BLUE = 0.3, 0.75, 1.0
BOTTOM = -0.2           # m, the floor on the map
TOP = 2.2               # m, where the balls are: just above the walls that RViz shows


def read_panes(path):
    """
    Return the panes in a file as a list of ((x, y, z), (x, y, z)). No file means no panes.

    z is the height of the floor it stands on. Without one it is on the first floor.
    """
    if not path.exists():
        return []
    panes = (yaml.safe_load(path.read_text()) or {}).get('panes') or []
    return [tuple((float(x), float(y), float(*z or [0.0])) for x, y, *z in pane)
            for pane in panes]


def write_panes(path, panes):
    """Save panes. The old file is only replaced once the new one is complete."""
    path.parent.mkdir(parents=True, exist_ok=True)
    new = path.with_suffix('.new')
    rows = [[[round(v, 3) for v in end] for end in pane] for pane in panes]
    new.write_text('# Glass on the map, in metres: the ends of each pane, x, y and floor height.\n'
                   + yaml.safe_dump({'panes': rows}, default_flow_style=None))
    new.replace(path)


class GlassMarker(Node):

    def __init__(self):
        super().__init__('glass_marker')
        self.path = Path(self.declare_parameter('file', '~/.ros/glass.yaml').value).expanduser()
        self.width = self.declare_parameter('new_width', 1.5).value
        self.ahead = self.declare_parameter('new_distance', 2.0).value
        self.panes = dict(enumerate(read_panes(self.path)))     # by number, which never changes
        self.next = len(self.panes)
        self.level = 0.0            # of the floor the drone is on

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.server = InteractiveMarkerServer(self, 'glass_marker')
        self.menu = MenuHandler()
        self.menu.insert('Delete this glass', callback=self.on_delete)
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Glass, 'glass', kept)
        self.create_subscription(Floors, 'floors', self.on_floors, kept)
        self.create_service(Trigger, 'add_glass', self.on_add)
        for number in self.panes:
            self.draw(number)
        self.server.applyChanges()
        self.publish()
        if self.panes:
            self.get_logger().warn(
                f'{len(self.panes)} panes of glass read from {self.path}. Check that they line '
                'up with the map: they only do if the drone starts from the same place.')

    # ---------- changes ----------
    def on_floors(self, msg):
        self.level = msg.levels[msg.number - 1]

    def on_add(self, _request, response):
        try:
            found = self.tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            response.message = 'The drone is not on the map yet. Take off first.'
            return response
        t, q = found.translation, found.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = t.x + self.ahead * math.cos(yaw), t.y + self.ahead * math.sin(yaw)
        across = -math.sin(yaw) * self.width / 2, math.cos(yaw) * self.width / 2
        self.panes[self.next] = ((x + across[0], y + across[1], self.level),
                                 (x - across[0], y - across[1], self.level))
        self.draw(self.next)
        self.next += 1
        self.changed()
        response.success = True
        response.message = 'Glass added. Drag the two balls at its top into place.'
        return response

    def on_drag(self, msg):
        """Move one end. Only once it is let go, so the drone never sees a half-way pane."""
        if msg.event_type != InteractiveMarkerFeedback.MOUSE_UP:
            return
        number, end = (int(v) for v in msg.marker_name.split()[1:])
        if number not in self.panes:
            return
        ends = list(self.panes[number])
        ends[end] = (msg.pose.position.x, msg.pose.position.y, ends[end][2])
        self.panes[number] = tuple(ends)
        self.draw(number)
        self.changed()

    def on_delete(self, msg):
        number = int(msg.marker_name.split()[1])
        if self.panes.pop(number, None) is None:
            return
        for name in (f'pane {number}', f'end {number} 0', f'end {number} 1'):
            self.server.erase(name)
        self.changed()

    def changed(self):
        self.server.applyChanges()
        write_panes(self.path, self.panes.values())
        self.publish()

    def publish(self):
        msg = Glass()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for (ax, ay, az), (bx, by, bz) in self.panes.values():
            msg.starts.append(Point(x=ax, y=ay, z=az))
            msg.ends.append(Point(x=bx, y=by, z=bz))
        self.pub.publish(msg)

    # ---------- drawing ----------
    def draw(self, number):
        """Show a pane, with a ball to drag at each end."""
        (ax, ay, level), (bx, by, _) = self.panes[number]
        turn = math.atan2(by - ay, bx - ax)
        middle = Pose()
        middle.position = Point(x=(ax + bx) / 2, y=(ay + by) / 2, z=level + (BOTTOM + TOP) / 2)
        middle.orientation.z, middle.orientation.w = math.sin(turn / 2), math.cos(turn / 2)
        sheet = self.shape(Marker.CUBE, 0.5, math.dist((ax, ay), (bx, by)), 0.04, TOP - BOTTOM)
        pane = InteractiveMarker(name=f'pane {number}', scale=1.0, pose=middle)
        pane.controls = [InteractiveMarkerControl(
            name='menu', interaction_mode=InteractiveMarkerControl.MENU, always_visible=True,
            markers=[sheet])]
        self.insert(pane)
        self.menu.apply(self.server, pane.name)

        for i, (x, y) in enumerate(((ax, ay), (bx, by))):
            end = InteractiveMarker(name=f'end {number} {i}', scale=0.5)
            end.pose.position = Point(x=x, y=y, z=level + TOP)
            control = InteractiveMarkerControl(
                name='move', interaction_mode=InteractiveMarkerControl.MOVE_PLANE,
                always_visible=True, markers=[self.shape(Marker.SPHERE, 1.0, 0.25, 0.25, 0.25)])
            # RViz moves it across the control's own x axis. This turns that to point up.
            control.orientation.w = control.orientation.y = math.sqrt(0.5)
            end.controls = [control]
            self.insert(end, self.on_drag)

    def insert(self, marker, callback=None):
        marker.header.frame_id = 'map'
        self.server.insert(marker, feedback_callback=callback)

    @staticmethod
    def shape(kind, alpha, x, y, z):
        marker = Marker(type=kind, scale=Vector3(x=x, y=y, z=z))
        marker.color.r, marker.color.g, marker.color.b = BLUE
        marker.color.a = alpha
        return marker


def main():
    rclpy.init()
    try:
        rclpy.spin(GlassMarker())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
