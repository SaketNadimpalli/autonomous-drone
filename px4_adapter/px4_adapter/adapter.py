"""PX4 adapter: the only node that knows about PX4.

In:   cmd_vel (geometry_msgs/Twist), body frame: x forward, y left, z up
      takeoff, land (std_srvs/Trigger)
Out:  PX4 offboard setpoints and vehicle commands (PX4 uses NED: north, east, down)
"""
import math
from enum import Enum

import rclpy
from geometry_msgs.msg import Twist
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

NAN = float('nan')
DT = 0.05               # control loop period, 20 Hz (PX4 needs more than 2 Hz)
WARMUP = 1.5            # s of streaming before PX4 accepts offboard mode
TAKEOFF_TIMEOUT = 20.0  # s


class State(Enum):
    IDLE = 0
    TAKEOFF = 1
    FLYING = 2
    LANDING = 3


def clamp(value, low, high):
    return max(low, min(high, value))


def body_to_ned(forward, left, heading):
    """Rotate a body-frame velocity into north and east, given the NED heading."""
    north = forward * math.cos(heading) + left * math.sin(heading)
    east = forward * math.sin(heading) - left * math.cos(heading)
    return north, east


class Px4Adapter(Node):

    def __init__(self):
        super().__init__('px4_adapter')
        self.takeoff_height = self.declare_parameter('takeoff_height', 1.5).value
        self.min_height = self.declare_parameter('min_height', 0.5).value
        self.max_height = self.declare_parameter('max_height', 5.0).value
        self.max_speed = self.declare_parameter('max_speed', 1.0).value
        self.max_climb = self.declare_parameter('max_climb', 0.5).value
        self.max_yaw_rate = self.declare_parameter('max_yaw_rate', 1.0).value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 1.0).value

        self.state = State.IDLE
        self.pos = None
        self.status = None
        self.cmd = Twist()
        self.cmd_time = -1e9
        self.engaged = False      # True once PX4 is armed and in offboard mode
        self.state_start = 0.0
        self.last_request = 0.0
        self.home = (0.0, 0.0, 0.0)
        self.target_z = 0.0
        self.target_yaw = 0.0

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        # Deeper queue: mode and arm commands go out back to back.
        command_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', command_qos)
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_position, qos)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, qos)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_service(Trigger, 'takeoff', self.on_takeoff)
        self.create_service(Trigger, 'land', self.on_land)
        self.create_timer(DT, self.loop)
        self.get_logger().info('Ready. Waiting for PX4 data.')

    # ---------- inputs ----------
    def on_position(self, msg):
        if self.pos is None:
            self.get_logger().info('Receiving position from PX4.')
        self.pos = msg

    def on_status(self, msg):
        self.status = msg

    def on_cmd(self, msg):
        self.cmd = msg
        self.cmd_time = self.now()

    def on_takeoff(self, _request, response):
        if self.pos is None or self.status is None:
            return self.reply(response, False, 'No data from PX4. Is the agent running?')
        if not (self.pos.xy_valid and self.pos.z_valid):
            return self.reply(response, False, 'PX4 has no valid position yet.')
        if self.state != State.IDLE or self.armed():
            return self.reply(response, False, 'Already armed or flying.')
        self.home = (self.pos.x, self.pos.y, self.pos.z)
        self.target_z = self.pos.z - self.takeoff_height
        self.target_yaw = self.pos.heading
        self.engaged = False
        self.set_state(State.TAKEOFF)
        return self.reply(response, True, f'Taking off to {self.takeoff_height:.1f} m.')

    def on_land(self, _request, response):
        if not self.armed():
            return self.reply(response, False, 'Not flying.')
        self.start_landing()
        return self.reply(response, True, 'Landing.')

    # ---------- control loop ----------
    def loop(self):
        if self.state == State.TAKEOFF:
            self.do_takeoff()
        elif self.state == State.FLYING:
            self.do_flying()
        elif self.state == State.LANDING:
            self.do_landing()

    def do_takeoff(self):
        self.send_setpoint([self.home[0], self.home[1], self.target_z], [NAN, NAN, NAN])
        elapsed = self.now() - self.state_start
        if elapsed > TAKEOFF_TIMEOUT:
            self.get_logger().error('Takeoff timed out. Check the PX4 terminal.')
            if self.armed():
                self.start_landing()
            else:
                self.set_state(State.IDLE)
            return
        if self.lost_control():
            return
        if not self.engaged:
            if self.armed() and self.in_offboard():
                self.engaged = True
            elif elapsed > WARMUP and self.now() - self.last_request > 1.0:
                self.last_request = self.now()
                self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        elif abs(self.pos.z - self.target_z) < 0.2:
            self.set_state(State.FLYING)

    def do_flying(self):
        if self.lost_control():
            return
        # No recent command means hover, never "keep doing the last thing".
        cmd = self.cmd if self.now() - self.cmd_time < self.cmd_timeout else Twist()
        forward, left = cmd.linear.x, cmd.linear.y
        speed = math.hypot(forward, left)
        if speed > self.max_speed:
            forward, left = (v * self.max_speed / speed for v in (forward, left))
        north, east = body_to_ned(forward, left, self.pos.heading)

        climb = clamp(cmd.linear.z, -self.max_climb, self.max_climb)
        self.target_z = clamp(self.target_z - climb * DT,
                              self.home[2] - self.max_height, self.home[2] - self.min_height)
        # ROS yaw is anticlockwise-positive, NED yaw is clockwise-positive.
        yaw = self.target_yaw - clamp(cmd.angular.z, -self.max_yaw_rate, self.max_yaw_rate) * DT
        self.target_yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        self.send_setpoint([NAN, NAN, self.target_z], [north, east, NAN])

    def do_landing(self):
        if not self.armed():
            self.set_state(State.IDLE)
        elif (self.status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND
                and self.now() - self.state_start > 2.0):
            self.get_logger().warn('PX4 left land mode. Adapter standing down.')
            self.set_state(State.IDLE)

    def lost_control(self):
        """If PX4 or a pilot changes mode, stand down instead of fighting it."""
        if self.engaged and not (self.armed() and self.in_offboard()):
            self.get_logger().warn('PX4 left offboard mode. Adapter standing down.')
            self.set_state(State.IDLE)
            return True
        return False

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def stamp(self):
        return self.get_clock().now().nanoseconds // 1000

    def armed(self):
        return (self.status is not None
                and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED)

    def in_offboard(self):
        return self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def set_state(self, state):
        self.get_logger().info(f'{self.state.name} -> {state.name}')
        self.state = state
        self.state_start = self.now()

    def start_landing(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.set_state(State.LANDING)

    def reply(self, response, success, message):
        response.success = success
        response.message = message
        return response

    def send_setpoint(self, position, velocity):
        mode = OffboardControlMode()
        mode.timestamp = self.stamp()
        mode.position = True
        mode.velocity = True
        self.mode_pub.publish(mode)
        sp = TrajectorySetpoint()
        sp.timestamp = self.stamp()
        sp.position = position
        sp.velocity = velocity
        sp.acceleration = [NAN, NAN, NAN]
        sp.jerk = [NAN, NAN, NAN]
        sp.yaw = self.target_yaw
        sp.yawspeed = NAN
        self.setpoint_pub.publish(sp)

    def send_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.stamp()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        if command == VehicleCommand.VEHICLE_CMD_NAV_LAND:
            msg.param4 = NAN            # keep current heading
            msg.param5 = NAN            # land right here
            msg.param6 = NAN
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Px4Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
