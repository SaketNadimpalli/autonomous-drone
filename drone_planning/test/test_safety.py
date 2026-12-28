"""Check the safety map on small made-up maps."""
from drone_planning.safety import BLOCKED, safety_map, UNKNOWN
import numpy as np
from scipy.ndimage import label

SQUARE = 0.05


def two_rooms(door=21):
    """Draw two 3 x 4 m rooms joined by a doorway, its width an odd number of 5 cm squares."""
    grid = np.zeros((80, 121), np.int8)
    grid[[0, -1], :] = grid[:, [0, 60, -1]] = 100
    half = door // 2
    grid[40 - half:40 + half + 1, 60] = 0
    return grid


def rooms_connected(cost):
    areas, _ = label((cost >= 0) & (cost < BLOCKED))
    return areas[40, 30] == areas[40, 90] != 0


def test_drone_stays_its_own_size_away_from_walls():
    cost = safety_map(two_rooms(), SQUARE, clearance=0.44, comfort=0.9)
    assert cost[40, 8] == BLOCKED       # 0.40 m from the wall
    assert cost[40, 9] < BLOCKED        # 0.45 m


def test_only_fits_through_a_wide_enough_doorway():
    assert rooms_connected(safety_map(two_rooms(21), SQUARE, 0.44, 0.9))      # 1.05 m
    assert not rooms_connected(safety_map(two_rooms(15), SQUARE, 0.44, 0.9))  # 0.75 m


def test_middle_of_the_doorway_is_cheapest():
    doorway = safety_map(two_rooms(), SQUARE, 0.44, 0.9)[:, 60]
    free = np.flatnonzero(doorway < BLOCKED)
    assert free[np.argmin(doorway[free])] == 40


def test_cost_falls_to_zero_in_open_space():
    row = safety_map(two_rooms(), SQUARE, 0.44, 0.9)[20, 9:31]
    assert (np.diff(row.astype(int)) <= 0).all()
    assert row[0] > 80 and row[-1] == 0


def test_stays_away_from_unseen_places_but_ignores_specks():
    grid = two_rooms()
    grid[:, 90:120] = UNKNOWN
    grid[40, 30] = UNKNOWN              # one missed square in the middle of a room
    cost = safety_map(grid, SQUARE, 0.44, 0.9)
    assert cost[40, 100] == UNKNOWN
    assert cost[40, 85] == BLOCKED      # 0.25 m from the unseen part
    assert cost[40, 30] == 0
