"""
Convert between PX4 and ROS coordinate frames.

World: PX4 uses NED (north, east, down), ROS uses ENU (east, north, up).
Body:  PX4 uses FRD (forward, right, down), ROS uses FLU (forward, left, up).
Quaternions are (w, x, y, z) and rotate from body to world.
"""
import math


def body_to_ned(forward, left, heading):
    """Rotate a body-frame velocity into north and east, given the NED heading."""
    north = forward * math.cos(heading) + left * math.sin(heading)
    east = forward * math.sin(heading) - left * math.cos(heading)
    return north, east


def ned_to_enu(v):
    """Swap north and east, and flip down to up."""
    return v[1], v[0], -v[2]


def frd_to_flu(v):
    """Flip right to left and down to up."""
    return v[0], -v[1], -v[2]


def attitude_to_ros(q):
    """
    Turn a PX4 attitude (FRD body in NED world) into a ROS one (FLU body in ENU world).

    This is q_ned_to_enu * q * q_flu_to_frd, multiplied out.
    """
    w, x, y, z = q
    s = math.sqrt(0.5)
    return s * (w + z), s * (x + y), s * (x - y), s * (w - z)


def yaw_of(q):
    """Return the turn about the vertical axis."""
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def flat(yaw):
    """Make an attitude that is turned but not tilted."""
    return math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)


def swap_heading(yaw):
    """Turn a ROS yaw (from east, anticlockwise) into a PX4 heading (from north, clockwise)."""
    return math.pi / 2 - yaw


def world_to_body(q, v):
    """Rotate a world-frame vector into the body frame, by the inverse of attitude q."""
    w, x, y, z = q
    # t = 2 * cross(-q_vec, v), result = v + w * t + cross(-q_vec, t)
    tx = 2.0 * (z * v[1] - y * v[2])
    ty = 2.0 * (x * v[2] - z * v[0])
    tz = 2.0 * (y * v[0] - x * v[1])
    return (v[0] + w * tx + z * ty - y * tz,
            v[1] + w * ty + x * tz - z * tx,
            v[2] + w * tz + y * tx - x * ty)
