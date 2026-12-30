"""Check the choice of floor, and that stairs come back from their file as they were."""
from drone_floors.floors import choose_floor, levels_of
from drone_floors.stairs_marker import FOOT, HEAD, landing_spot, read_stairs, StairsMarker
from drone_floors.stairs_marker import write_stairs
import pytest
import rclpy
from visualization_msgs.msg import InteractiveMarkerFeedback

LEVELS = [0.0, 2.7]


def fly(heights, number=1, between=False):
    """Return each change of (number, between) along the way."""
    seen = [(number, between)]
    for height in heights:
        now = choose_floor(height, LEVELS, *seen[-1])
        if now != seen[-1]:
            seen.append(now)
    return seen


def climb(a, b):
    steps = 200
    return [a + (b - a) * i / steps for i in range(steps + 1)]


def test_up_and_down_the_stairs():
    assert fly(climb(0.0, 3.9)) == [(1, False), (1, True), (2, False)]
    assert fly(climb(3.9, 1.2), 2) == [(2, False), (2, True), (1, False)]


def test_no_flicker_at_the_border():
    assert len(fly([2.05, 2.12, 2.05, 2.12, 2.05])) == 2


def test_one_floor_never_ends():
    assert choose_floor(4.0, [0.0], 1, False) == (1, False)


def test_levels():
    assert levels_of([]) == [0.0]
    assert levels_of([5.4, 2.7, 2.8]) == [0.0, 2.7, 5.4]


def test_landing_spots():
    stairs = (1.0, 0.0, 0.0), (1.0, 3.0, 2.7)
    assert landing_spot(stairs, HEAD, 0.5) == pytest.approx((1.0, 3.5, 1.5708), abs=1e-3)
    assert landing_spot(stairs, FOOT, 0.5) == pytest.approx((1.0, -0.5, -1.5708), abs=1e-3)


def test_stairs_survive_a_restart(tmp_path):
    path = tmp_path / 'new_folder' / 'stairs.yaml'
    assert read_stairs(path) == []
    stairs = [((6.95, -0.5, 0.0), (6.95, 2.75, 2.7))]
    write_stairs(path, stairs)
    assert read_stairs(path) == stairs


def test_saved_stairs_are_not_used_until_checked(tmp_path):
    path = tmp_path / 'stairs.yaml'
    write_stairs(path, [((0.0, 0.0, 0.0), (0.0, 3.0, 2.7))])
    rclpy.init(args=['--ros-args', '-p', f'file:={path}'])
    try:
        node = StairsMarker()
        sent, goals = [], []
        node.pub.publish, node.goal_pub.publish = sent.append, goals.append
        node.publish()
        node.fly(0, HEAD)
        assert not sent[-1].feet and not goals
        node.on_check(InteractiveMarkerFeedback(marker_name='ramp 0'))
        node.fly(0, HEAD)
        assert len(sent[-1].feet) == 1
        assert goals[0].pose.position.z == pytest.approx(3.9)
    finally:
        rclpy.shutdown()
