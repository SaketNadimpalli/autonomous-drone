"""Check the frame conversions against cases that are easy to picture."""
import math

from px4_adapter.frames import (attitude_to_ros, body_to_ned, flat, ned_to_enu, swap_heading,
                                world_to_body, yaw_of)
import pytest


def yaw_quaternion(yaw):
    return math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)


def ros_yaw(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


@pytest.mark.parametrize('px4_heading, expected', [
    (0.0, math.pi / 2),             # north is +y in ROS
    (math.pi / 2, 0.0),             # east is +x in ROS
    (-math.pi / 2, math.pi),        # west is -x in ROS
])
def test_heading(px4_heading, expected):
    yaw = ros_yaw(attitude_to_ros(yaw_quaternion(px4_heading)))
    assert math.cos(yaw - expected) == pytest.approx(1.0)


def test_nose_up_is_nose_up_in_ros():
    # Facing east with the nose 0.2 rad up. ROS pitch is negative when the nose is up.
    cy, sy = math.cos(math.pi / 4), math.sin(math.pi / 4)
    cp, sp = math.cos(0.1), math.sin(0.1)
    q = attitude_to_ros((cy * cp, -sy * sp, cy * sp, sy * cp))
    up_in_body = world_to_body(q, (0.0, 0.0, 1.0))
    assert up_in_body == pytest.approx((math.sin(0.2), 0.0, math.cos(0.2)))


def test_velocity_round_trip():
    # A body velocity turned into NED and back through ROS must be unchanged.
    for heading in (0.0, 0.7, 2.5, -1.9):
        north, east = body_to_ned(1.0, 0.5, heading)
        q = attitude_to_ros(yaw_quaternion(heading))
        body = world_to_body(q, ned_to_enu((north, east, 0.0)))
        assert body == pytest.approx((1.0, 0.5, 0.0))


def test_flat_drops_the_tilt():
    # Turned 0.7 rad with the nose 0.2 rad down: the turn stays, the tilt goes.
    cy, sy = math.cos(0.35), math.sin(0.35)
    cp, sp = math.cos(0.1), math.sin(0.1)
    upright = flat(yaw_of((cy * cp, -sy * sp, cy * sp, sy * cp)))
    assert upright == pytest.approx((cy, 0.0, 0.0, sy))


def test_heading_to_px4_and_back():
    for yaw in (0.0, 1.0, -2.0):
        back = yaw_of(attitude_to_ros(flat(swap_heading(yaw))))
        assert math.cos(back - yaw) == pytest.approx(1.0)
