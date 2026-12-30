"""
A goal you can drag around in RViz, in 3D, and then click to fly there.

In:   what you do with the handle in RViz, through the interactive_markers library
      safety_layers (drone_msgs/SafetyLayers), to colour it: can the drone go there?
      floors (drone_msgs/Floors), for the height of each floor
      flying (std_msgs/Bool) and the map -> base_link transform. The handle appears next to the
      drone after takeoff
Out:  goal_pose (geometry_msgs/PoseStamped), the same topic as the "2D Goal Pose" button, but with
      the height filled in

    the square around it   drag it across the map
    the blue arrows        drag it up or down, also to another floor
    the blue ring          turn it to choose where the drone faces
    the ball               click it to fly there

Green is free. Yellow has not been seen yet by the camera, so the drone may first go and look.
Red is blocked, or not on the map yet.
"""
import math

from drone_msgs.msg import Floors, SafetyLayers
from drone_planning.grid import Layers
from drone_planning.safety import BLOCKED, HIDDEN, UNKNOWN
from geometry_msgs.msg import Point, PoseStamped, Vector3
from interactive_markers import InteractiveMarkerServer, MenuHandler
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import (
    InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker)

NAME = 'goal'
FREE = 'free', ColorRGBA(r=0.2, g=0.85, b=0.3, a=0.9)
UNSEEN = 'not looked at yet', ColorRGBA(r=1.0, g=0.8, b=0.1, a=0.9)
NO_ENTRY = 'cannot fly here', ColorRGBA(r=0.9, g=0.2, b=0.2, a=0.9)


def state_of(layers, place):
    """Return whether the drone can fly to a place, as a word and a colour."""
    square = layers.square(place) if layers else None
    if square is None or layers.cost[square] in (BLOCKED, UNKNOWN):
        return NO_ENTRY
    return UNSEEN if layers.cost[square] == HIDDEN else FREE


def allowed_height(height, levels, lowest, highest):
    """Return the closest height where the drone may fly, on any floor."""
    return min((min(max(height, level + lowest), level + highest) for level in levels),
               key=lambda allowed: abs(allowed - height))


class GoalHandle(Node):

    def __init__(self):
        super().__init__('goal_handle')
        self.lowest = self.declare_parameter('lowest', 0.8).value
        self.highest = self.declare_parameter('highest', 2.0).value
        self.layers = None
        self.levels = [0.0]
        self.level = 0.0            # of the floor the drone is on
        self.pose = None            # of the handle. None while it is not shown
        self.state = None           # what it was last drawn as
        self.dragging = False

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.server = InteractiveMarkerServer(self, 'goal_handle')
        self.menu = MenuHandler()
        self.menu.insert('Fly here', callback=self.on_fly)
        self.menu.insert('Bring it to the drone', callback=self.on_bring)
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goal_pub = self.create_publisher(PoseStamped, 'goal_pose', 10)
        self.create_subscription(SafetyLayers, 'safety_layers', self.on_layers, kept)
        self.create_subscription(Floors, 'floors', self.on_floors, kept)
        self.create_subscription(Bool, 'flying', self.on_flying, kept)

    # ---------- inputs ----------
    def on_flying(self, msg):
        if msg.data and self.pose is None:
            self.bring()

    def on_floors(self, msg):
        level = msg.levels[msg.number - 1]
        moved = abs(level - self.level) > 1.0
        self.levels, self.level = list(msg.levels), level
        if moved and self.pose is not None and not self.dragging:
            self.bring()            # come along to the other floor

    def on_layers(self, msg):
        self.layers = Layers(msg)
        if self.pose is not None and not self.dragging:
            self.draw()

    def on_feedback(self, msg):
        kind = msg.event_type
        if kind == InteractiveMarkerFeedback.BUTTON_CLICK:
            self.on_fly(msg)
        elif kind == InteractiveMarkerFeedback.POSE_UPDATE:
            self.dragging = True
            self.pose = msg.pose
        elif kind == InteractiveMarkerFeedback.MOUSE_UP:
            self.dragging = False
            self.pose = msg.pose
            self.pose.position.z = allowed_height(
                self.pose.position.z, self.levels, self.lowest, self.highest)
            self.draw(moved=True)

    def on_fly(self, _msg):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose = self.pose
        p = goal.pose.position
        self.get_logger().info(f'Goal set at {p.x:.1f}, {p.y:.1f}, {p.z:.1f} m high.')
        self.goal_pub.publish(goal)

    def on_bring(self, _msg):
        self.bring()

    def bring(self):
        """Put the handle 1 m in front of the drone, facing the same way."""
        try:
            found = self.tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            return
        t, q = found.translation, found.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = PoseStamped().pose
        self.pose.position = Point(
            x=t.x + math.cos(yaw), y=t.y + math.sin(yaw),
            z=allowed_height(t.z, [self.level], self.lowest, self.highest))
        self.pose.orientation.z, self.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.draw(moved=True)

    # ---------- drawing ----------
    def draw(self, moved=False):
        """Send the handle to RViz, but only if it looks different."""
        p = self.pose.position
        state = state_of(self.layers, (p.x, p.y, p.z))
        if state is self.state and not moved:
            return
        self.state = state
        word, colour = state
        handle = InteractiveMarker(name=NAME, scale=1.2, pose=self.pose)
        handle.header.frame_id = 'map'
        handle.description = f'{p.z:.1f} m high: {word}'

        ball = Marker(type=Marker.SPHERE, color=colour, scale=Vector3(x=0.3, y=0.3, z=0.3))
        nose = Marker(type=Marker.ARROW, color=colour, scale=Vector3(x=0.55, y=0.08, z=0.08))
        pole = Marker(type=Marker.CYLINDER, color=colour)
        pole.scale = Vector3(x=0.02, y=0.02, z=p.z)
        pole.pose.position.z = -p.z / 2         # down to the map, to show where it is
        handle.controls = [
            InteractiveMarkerControl(
                name='fly', interaction_mode=InteractiveMarkerControl.BUTTON,
                always_visible=True, markers=[ball, nose, pole]),
            self.control('across', InteractiveMarkerControl.MOVE_PLANE),
            self.control('height', InteractiveMarkerControl.MOVE_AXIS),
            self.control('turn', InteractiveMarkerControl.ROTATE_AXIS)]
        self.server.insert(handle, feedback_callback=self.on_feedback)
        self.menu.apply(self.server, NAME)
        self.server.applyChanges()

    @staticmethod
    def control(name, mode):
        """Return a part to drag. RViz draws arrows, a ring or a square that fit the mode."""
        control = InteractiveMarkerControl(name=name, interaction_mode=mode)
        # RViz uses the control's own x axis. This turns that to point up.
        control.orientation.w = control.orientation.y = math.sqrt(0.5)
        if mode == InteractiveMarkerControl.MOVE_PLANE:
            size = 0.75
            square = Marker(type=Marker.LINE_STRIP, scale=Vector3(x=0.08),
                            color=ColorRGBA(r=0.3, g=0.7, b=1.0, a=0.9))
            square.points = [Point(x=x * size, y=y * size) for x, y in
                             ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))]
            control.markers = [square]
            control.always_visible = True
        return control


def main():
    rclpy.init()
    try:
        rclpy.spin(GoalHandle())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
