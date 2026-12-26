"""Check that SLAM fixes are carried forward correctly between scans."""
import math

from px4_adapter.slam_track import SlamTrack
import pytest


def drive(track, start, end, vx=0.0, vy=0.0, yaw_rate=0.0):
    for k in range(round(start * 50), round(end * 50) + 1):
        track.add_motion(k / 50, vx, vy, yaw_rate, 0.0)


def test_no_fix_means_no_position():
    track = SlamTrack(timeout=1.0)
    drive(track, 0.0, 1.0)
    assert track.position() is None


def test_late_fix_is_carried_forward():
    # Moving at 1 m/s. A fix measured at 0.5 s arrives at 1 s: we are 0.5 m further on.
    track = SlamTrack(timeout=1.0)
    drive(track, 0.0, 1.0, vx=1.0, yaw_rate=0.2)
    track.add_fix(0.5, 10.0, 5.0, 0.0)
    assert track.position() == pytest.approx((10.5, 5.0, 0.1))


def test_movement_is_turned_to_match_slam():
    # PX4 thinks it moves along x, but SLAM sees it facing 90 degrees further round.
    track = SlamTrack(timeout=1.0)
    drive(track, 0.0, 1.0, vx=1.0)
    track.add_fix(0.5, 0.0, 0.0, math.pi / 2)
    assert track.position() == pytest.approx((0.0, 0.5, math.pi / 2))


def test_old_fix_is_dropped():
    track = SlamTrack(timeout=1.0)
    drive(track, 0.0, 0.5)
    track.add_fix(0.5, 1.0, 1.0, 0.0)
    drive(track, 0.52, 1.4)
    assert track.position() is not None
    drive(track, 1.42, 2.0)
    assert track.position() is None
