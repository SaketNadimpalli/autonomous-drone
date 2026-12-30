"""
PX4 adapter: the only node that knows about PX4.

In:   cmd_vel (geometry_msgs/Twist), body frame: x forward, y left, z up. From a person
      cmd_vel_auto (geometry_msgs/Twist): the same, from our own nodes. cmd_vel goes first
      takeoff, land (std_srvs/Trigger)
      slam_pose (geometry_msgs/PoseStamped): where SLAM says the drone is. PX4 gets it as an
      outside position, and uses it if EKF2_EV_CTRL is set
      height (geometry_msgs/PointStamped): the drone's height in odom, sent along with it
Out:  odom (nav_msgs/Odometry) and the odom -> base_link transform
      odom -> base_footprint transform: the same, but flat on the floor
      flying (std_msgs/Bool): True while it follows velocity commands
      PX4 offboard setpoints and vehicle commands (PX4 uses NED: north, east, down)
"""
import math
from enum import Enum

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from px4_msgs.msg import (FailsafeFlags, OffboardControlMode, TrajectorySetpoint,
                          VehicleCommand, VehicleCommandAck, VehicleLocalPosition,
                          VehicleOdometry, VehicleStatus)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from px4_adapter.frames import (attitude_to_ros, body_to_ned, flat, frd_to_flu, ned_to_enu,
                                swap_heading, world_to_body, yaw_of)
from px4_adapter.slam_track import SlamTrack

NAN = float('nan')
DT = 0.05               # control loop period, 20 Hz (PX4 needs more than 2 Hz)
WARMUP = 1.5            # s of streaming before PX4 accepts offboard mode
ODOM_PERIOD = 0.02      # s, shortest gap between odometry messages
TAKEOFF_TIMEOUT = 20.0  # s
SLAM_TIMEOUT = 1.0      # s without a SLAM position before PX4 stops getting it
HEIGHT_TIMEOUT = 0.3    # s without a height before PX4 is told not to rely on it
SLAM_VARIANCE = 0.01    # m2, so 10 cm. PX4 does not go below EKF2_EVP_NOISE anyway
NO_IDEA = 1e4           # m2, a height that PX4 should ignore
SLOW = 0.2              # m/s, slow enough to pick a spot to hold
RELEASE_TIMEOUT = 5.0   # s to keep trying to move PX4 out of offboard once disarmed

# PX4 (main mode, sub mode) pairs for VEHICLE_CMD_DO_SET_MODE
MODE_OFFBOARD = (6.0, 0.0)
MODE_LOITER = (4.0, 3.0)

# PX4 problem flags that can stop an offboard takeoff, in plain words
ARMING_PROBLEMS = {
    'angular_velocity_invalid': 'no valid gyro data',
    'attitude_invalid': 'no valid attitude estimate',
    'local_position_invalid': 'no valid local position',
    'local_velocity_invalid': 'no valid local velocity',
    'offboard_control_signal_lost': 'PX4 is not receiving offboard setpoints',
    'gcs_connection_lost': 'no ground station (only blocks arming if NAV_DLL_ACT > 0)',
    'battery_unhealthy': 'battery unhealthy',
    'battery_warning': 'battery low',
    'geofence_breached': 'outside the geofence',
    'fd_critical_failure': 'failure detector tripped',
    'fd_esc_arming_failure': 'an ESC failed to arm',
    'fd_motor_failure': 'motor failure',
}


class State(Enum):
    IDLE = 0
    TAKEOFF = 1
    FLYING = 2
    LANDING = 3


def clamp(value, low, high):
    return max(low, min(high, value))


class Px4Adapter(Node):

    def __init__(self):
        super().__init__('px4_adapter')
        self.takeoff_height = self.declare_parameter('takeoff_height', 1.2).value
        self.min_height = self.declare_parameter('min_height', 0.5).value
        self.max_height = self.declare_parameter('max_height', 5.0).value
        self.max_speed = self.declare_parameter('max_speed', 1.0).value
        self.max_climb = self.declare_parameter('max_climb', 0.5).value
        self.max_yaw_rate = self.declare_parameter('max_yaw_rate', 1.0).value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 1.0).value

        self.state = State.IDLE
        self.pos = None
        self.status = None
        self.flags = None
        self.odom_time = 0        # us, PX4 time of the last odometry we published
        self.odom_resets = None
        self.acks = {}            # latest PX4 answer to each command, by command id
        self.cmd = Twist()
        self.cmd_time = -1e9
        self.auto_cmd = Twist()
        self.auto_time = -1e9
        self.engaged = False      # True once PX4 is armed and in offboard mode
        self.state_start = 0.0
        self.last_request = 0.0
        self.releasing = False    # True while moving a disarmed PX4 out of offboard
        self.home = (0.0, 0.0, 0.0)
        self.ground = -math.inf   # the lowest place it took off from, in PX4's z
        self.target_z = 0.0
        self.target_yaw = 0.0
        self.hold = None          # north and east of the spot to stay at, when not told to move
        self.hold_resets = None
        self.slam = SlamTrack(SLAM_TIMEOUT)
        self.height = None        # (time, height in odom)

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
        self.create_subscription(
            FailsafeFlags, '/fmu/out/failsafe_flags', self.on_flags, qos)
        self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack', self.on_ack, command_qos)
        self.create_subscription(
            VehicleOdometry, '/fmu/out/vehicle_odometry', self.on_odometry, qos)
        self.slam_pub = self.create_publisher(
            VehicleOdometry, '/fmu/in/vehicle_visual_odometry', qos)
        self.create_subscription(PoseStamped, 'slam_pose', self.on_slam_pose, 10)
        self.create_subscription(PointStamped, 'height', self.on_height, 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf = TransformBroadcaster(self)
        self.flying_pub = self.create_publisher(Bool, 'flying', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.flying_pub.publish(Bool(data=False))
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_subscription(Twist, 'cmd_vel_auto', self.on_auto_cmd, 10)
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
        old = self.status
        if old is None or (old.arming_state, old.nav_state) != (msg.arming_state, msg.nav_state):
            self.get_logger().debug(
                f'PX4 status: arming_state={msg.arming_state} nav_state={msg.nav_state}')
        self.status = msg

    def on_flags(self, msg):
        self.flags = msg

    def on_ack(self, msg):
        self.acks[msg.command] = msg.result
        self.get_logger().debug(f'PX4 answered command {msg.command}: result={msg.result}')

    def on_odometry(self, msg):
        """Republish PX4's estimate in ROS frames, stamped with the time it was measured."""
        if 0 <= msg.timestamp_sample - self.odom_time < ODOM_PERIOD * 1e6:
            return
        if math.isnan(msg.position[0]) or math.isnan(msg.q[0]):
            return
        self.odom_time = msg.timestamp_sample
        # Resets are normal while PX4 starts up, but in flight they can bend the map.
        if self.armed() and self.odom_resets != msg.reset_counter:
            self.get_logger().warn('PX4 reset its state estimate. Odometry may have jumped.')
        self.odom_resets = msg.reset_counter

        position = ned_to_enu([float(v) for v in msg.position])
        attitude = attitude_to_ros([float(v) for v in msg.q])
        velocity = world_to_body(attitude, ned_to_enu([float(v) for v in msg.velocity]))
        rates = frd_to_flu([float(v) for v in msg.angular_velocity])

        odom = Odometry()
        odom.header.stamp = Time(nanoseconds=msg.timestamp_sample * 1000).to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        p.x, p.y, p.z = position
        q.w, q.x, q.y, q.z = attitude
        linear, angular = odom.twist.twist.linear, odom.twist.twist.angular
        linear.x, linear.y, linear.z = velocity
        angular.x, angular.y, angular.z = rates
        self.odom_pub.publish(odom)

        # base_footprint is the drone's shadow on the floor: no height, no tilt. SLAM uses it.
        # It must go first: slam_toolbox starts on a scan as soon as base_link arrives, and
        # skips the scan if base_footprint is not there yet.
        x, y, z = position
        yaw = yaw_of(attitude)
        self.tf.sendTransform([
            self.transform(odom.header, 'base_footprint', (x, y, 0.0), flat(yaw)),
            self.transform(odom.header, 'base_link', (x, y, z), attitude),
        ])

        east, north, _ = ned_to_enu([float(v) for v in msg.velocity])
        self.slam.add_motion(msg.timestamp_sample * 1e-6, east, north, rates[2], yaw)
        self.send_slam_position(msg)

    def on_slam_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.slam.add_fix(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9,
                          p.x, p.y, yaw_of((q.w, q.x, q.y, q.z)))

    def on_height(self, msg):
        self.height = (Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, msg.point.z)

    def send_slam_position(self, px4):
        """Give PX4 the drone's place on SLAM's map, at the time of PX4's own estimate."""
        place = self.slam.position()
        if place is None:
            return
        x, y, yaw = place
        msg = VehicleOdometry()
        msg.timestamp = self.stamp()
        msg.timestamp_sample = px4.timestamp_sample
        msg.pose_frame = VehicleOdometry.POSE_FRAME_NED
        # PX4 needs a height to accept the message. Without a recent one, send its own back and
        # say it is worth nothing.
        time = px4.timestamp_sample * 1e-6
        if self.height is not None and time - self.height[0] < HEIGHT_TIMEOUT:
            down, down_variance = -self.height[1], SLAM_VARIANCE
        else:
            down, down_variance = float(px4.position[2]), NO_IDEA
        msg.position = [y, x, down]
        msg.position_variance = [SLAM_VARIANCE, SLAM_VARIANCE, down_variance]
        msg.q = list(flat(swap_heading(yaw)))
        msg.velocity_frame = VehicleOdometry.VELOCITY_FRAME_UNKNOWN
        for field in ('velocity', 'angular_velocity', 'orientation_variance',
                      'velocity_variance'):
            setattr(msg, field, [NAN] * 3)
        self.slam_pub.publish(msg)

    @staticmethod
    def transform(header, child, position, attitude):
        tf = TransformStamped(header=header, child_frame_id=child)
        t, q = tf.transform.translation, tf.transform.rotation
        t.x, t.y, t.z = position
        q.w, q.x, q.y, q.z = attitude
        return tf

    def on_cmd(self, msg):
        self.cmd = msg
        self.cmd_time = self.now()

    def on_auto_cmd(self, msg):
        self.auto_cmd = msg
        self.auto_time = self.now()

    def on_takeoff(self, _request, response):
        if self.pos is None or self.status is None:
            return self.reply(response, False, 'No data from PX4. Is the agent running?')
        if self.now() == 0.0:
            return self.reply(response, False, 'No /clock yet, but use_sim_time is on.')
        if not (self.pos.xy_valid and self.pos.z_valid):
            return self.reply(response, False, 'PX4 has no valid position yet.')
        if self.state != State.IDLE or self.armed():
            return self.reply(response, False, 'Already armed or flying.')
        self.home = (self.pos.x, self.pos.y, self.pos.z)
        # Down is positive. After a landing upstairs, it must still be able to fly down again.
        self.ground = max(self.pos.z, self.ground)
        self.target_z = self.pos.z - self.takeoff_height
        self.target_yaw = self.pos.heading
        self.engaged = False
        self.releasing = False
        self.acks.clear()
        self.set_state(State.TAKEOFF)
        return self.reply(response, True, f'Taking off to {self.takeoff_height:.1f} m.')

    def on_land(self, _request, response):
        if not self.armed():
            return self.reply(response, False, 'Not flying.')
        self.start_landing()
        return self.reply(response, True, 'Landing.')

    # ---------- control loop ----------
    def loop(self):
        if self.state != State.IDLE:
            self.get_logger().debug(
                f'{self.state.name}: height={self.home[2] - self.pos.z:.2f} m, '
                f'target={self.home[2] - self.target_z:.2f} m, '
                f'cmd age={min(self.now() - self.cmd_time, 99.0):.1f} s',
                throttle_duration_sec=1.0)
        if self.state == State.IDLE:
            self.do_idle()
        elif self.state == State.TAKEOFF:
            self.do_takeoff()
        elif self.state == State.FLYING:
            self.do_flying()
        elif self.state == State.LANDING:
            self.do_landing()

    def do_idle(self):
        """
        After a flight or failed takeoff, move a disarmed PX4 from offboard to loiter.

        PX4 returns to the last selected mode when it disarms. Left in offboard with
        no setpoints arriving, it fails its preflight checks.
        """
        if not self.releasing:
            return
        if self.armed():
            self.releasing = False      # someone else is flying: leave the mode alone
        elif self.now() - self.state_start > RELEASE_TIMEOUT:
            self.releasing = False
            if self.in_offboard():
                self.get_logger().error('PX4 is still in offboard mode. '
                                        'Run "commander mode auto:loiter" in PX4.')
        elif self.in_offboard() and self.now() - self.last_request > 1.0:
            self.last_request = self.now()
            self.set_mode(MODE_LOITER)

    def do_takeoff(self):
        self.send_setpoint([self.home[0], self.home[1], self.target_z], [NAN, NAN, NAN])
        elapsed = self.now() - self.state_start
        if elapsed > TAKEOFF_TIMEOUT:
            if self.armed():
                self.get_logger().error('Takeoff timed out while armed. Landing.')
                self.start_landing()
            else:
                self.get_logger().error(f'Takeoff timed out. {self.why_not_armed()}')
                self.release_offboard()
            return
        if self.lost_control():
            return
        if not self.engaged:
            if self.armed() and self.in_offboard():
                self.engaged = True
            elif elapsed > WARMUP and self.now() - self.last_request > 1.0:
                self.last_request = self.now()
                self.set_mode(MODE_OFFBOARD)
                self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        elif abs(self.pos.z - self.target_z) < 0.2:
            self.set_state(State.FLYING)

    def do_flying(self):
        if self.lost_control():
            return
        # A person always goes before our own nodes. No recent command means hover, never
        # "keep doing the last thing".
        if self.now() - self.cmd_time < self.cmd_timeout:
            cmd = self.cmd
        elif self.now() - self.auto_time < self.cmd_timeout:
            cmd = self.auto_cmd
        else:
            cmd = Twist()
        forward, left = cmd.linear.x, cmd.linear.y
        speed = math.hypot(forward, left)
        if speed > self.max_speed:
            forward, left = (v * self.max_speed / speed for v in (forward, left))
        north, east = body_to_ned(forward, left, self.pos.heading)

        climb = clamp(cmd.linear.z, -self.max_climb, self.max_climb)
        self.target_z = clamp(self.target_z - climb * DT,
                              self.ground - self.max_height, self.ground - self.min_height)
        # ROS yaw is anticlockwise-positive, NED yaw is clockwise-positive.
        yaw = self.target_yaw - clamp(cmd.angular.z, -self.max_yaw_rate, self.max_yaw_rate) * DT
        self.target_yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        if speed > 0.0:
            self.hold = None
            self.send_setpoint([NAN, NAN, self.target_z], [north, east, NAN])
        elif self.find_hold():
            self.send_setpoint([*self.hold, self.target_z], [NAN, NAN, NAN])
        else:
            self.send_setpoint([NAN, NAN, self.target_z], [0.0, 0.0, NAN])

    def find_hold(self):
        """Pick the spot to stay at, once the drone has slowed down."""
        # After a jump in PX4's estimate the old spot means nothing: pick a new one.
        if self.hold_resets != self.pos.xy_reset_counter:
            self.hold = None
        if self.hold is None and math.hypot(self.pos.vx, self.pos.vy) < SLOW:
            self.hold = (self.pos.x, self.pos.y)
            self.hold_resets = self.pos.xy_reset_counter
        return self.hold is not None

    def do_landing(self):
        if not self.armed():
            self.release_offboard()
        elif (self.status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND
                and self.now() - self.state_start > 2.0):
            self.get_logger().warn('PX4 left land mode. Adapter standing down.')
            self.set_state(State.IDLE)

    def lost_control(self):
        """If PX4 or a pilot changes mode, stand down instead of fighting it."""
        if self.engaged and not (self.armed() and self.in_offboard()):
            if self.armed():
                self.get_logger().warn('PX4 left offboard mode. Adapter standing down.')
                self.set_state(State.IDLE)
            else:
                self.get_logger().warn('PX4 disarmed. Adapter standing down.')
                self.release_offboard()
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
        self.hold = None
        self.get_logger().info(f'{self.state.name} -> {state.name}')
        self.state = state
        self.state_start = self.now()
        self.flying_pub.publish(Bool(data=state == State.FLYING))

    def release_offboard(self):
        self.releasing = True
        self.set_state(State.IDLE)

    def why_not_armed(self):
        """Explain a failed takeoff from PX4's command answers and problem flags."""
        ack = self.acks.get(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM)
        if ack is None:
            return 'PX4 never answered the arm command.'
        if ack == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
            return 'PX4 accepted the arm command but is not armed now.'
        if self.status.pre_flight_checks_pass:
            return 'PX4 refused to arm although its preflight checks pass.'
        problems = [text for flag, text in ARMING_PROBLEMS.items()
                    if self.flags is not None and getattr(self.flags, flag)]
        found = '; '.join(problems) or 'no known flag is set'
        return (f'PX4 refused to arm, preflight checks failing. Possible causes: {found}. '
                'Run "commander check" in PX4 for the full list.')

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

    def set_mode(self, mode):
        main_mode, sub_mode = mode
        self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, main_mode, sub_mode)

    def send_command(self, command, param1=0.0, param2=0.0, param3=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.stamp()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.param3 = param3
        if command == VehicleCommand.VEHICLE_CMD_NAV_LAND:
            msg.param4 = NAN            # keep current heading
            msg.param5 = NAN            # land right here
            msg.param6 = NAN
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.get_logger().debug(f'Sent command {command}: {param1}, {param2}, {param3}')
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
