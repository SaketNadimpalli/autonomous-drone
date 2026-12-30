"""Check scan matching in a made-up room, where the right answer is known."""
import math

from drone_slam.matching import match, place, RecentScans, WallDistance
import numpy as np
import pytest

SQUARE = 0.05


def room(width, height, ends=True):
    """Draw a map of an empty room with its corner at (0, 0). Without ends: a corridor."""
    grid = np.zeros((int(height / SQUARE), int(width / SQUARE)), np.int8)
    grid[[0, -1], :] = 100
    if ends:
        grid[:, [0, -1]] = 100
    return WallDistance(grid, SQUARE, 0.0, 0.0)


def scan(width, height, pose):
    """List the points a lidar at this pose would see on the middle of the wall squares."""
    a = np.linspace(-math.pi, math.pi, 360, endpoint=False) + pose[2]
    low, high = SQUARE / 2, np.array([width, height]) - SQUARE / 2
    with np.errstate(divide='ignore'):
        x = np.where(np.cos(a) > 0, high[0] - pose[0], low - pose[0]) / np.cos(a)
        y = np.where(np.sin(a) > 0, high[1] - pose[1], low - pose[1]) / np.sin(a)
    r = np.minimum(x, y)
    return np.column_stack([r * np.cos(a - pose[2]), r * np.sin(a - pose[2])])


@pytest.mark.parametrize('slip', [(0.0, 0.0, 0.0), (0.3, -0.2, 0.1), (-0.25, 0.3, -0.15)])
def test_finds_the_true_pose(slip):
    true = np.array([1.5, 1.2, 0.4])
    pose, score = match(scan(4, 3, true), room(4, 3), true + slip)
    assert pose == pytest.approx(true, abs=0.01)
    assert score > 0.95


def test_gives_up_in_a_corridor():
    points = scan(8, 2, (4.0, 1.0, 0.0))
    sides = points[np.abs(points[:, 0]) < 2.5]
    assert match(sides, room(8, 2, ends=False), (4.0, 1.0, 0.0))[0] is None


def test_wrong_place_scores_badly():
    _, score = match(scan(4, 3, (1.5, 1.2, 0.0)), room(9, 7), (4.5, 3.5, 0.0))
    assert score < 0.5


def test_follows_the_last_scans_without_a_map():
    recent = RecentScans()
    assert recent.map() is None
    start = np.array([1.5, 1.2, 0.4])
    recent.add(place(scan(4, 3, start), start))
    for _ in range(3):                  # flying on, 15 cm at a time
        true = start + (0.15, 0.1, 0.05)
        pose, score = match(scan(4, 3, true), recent.map(), start)
        assert score > 0.8
        recent.add(place(scan(4, 3, true), pose))
        start = true
    assert pose == pytest.approx(true, abs=0.03)
