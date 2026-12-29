"""Check the safety map on small made-up maps."""
from drone_planning.safety import (BLOCKED, columns_level_with, extra_walls, HIDDEN,
                                   safety_map, UNKNOWN)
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


def test_only_cubes_level_with_the_drone_count():
    # One column for each case, 2 m high. The drone flies at 1.2 m, needing 0.34 m and 0.25 m.
    solid = np.zeros((6, 1, 40), bool)
    for i, z in enumerate([0.5, 0.8, 0.9, 1.2, 1.4, 1.5]):
        solid[i, 0, int(z / SQUARE + 0.5)] = True
    free = ~solid
    hit, unseen = columns_level_with(solid, free, 0.0, SQUARE, 1.2, 0.34, 0.25)
    assert hit[:, 0].tolist() == [False, False, True, True, True, False]
    assert not unseen.any()


def test_unseen_cubes_only_matter_level_with_the_drone():
    solid = np.zeros((2, 1, 40), bool)
    free = ~solid
    free[0, 0, 24] = free[1, 0, 2] = False
    _, unseen = columns_level_with(solid, free, 0.0, SQUARE, 1.2, 0.34, 0.25)
    assert unseen[:, 0].tolist() == [True, False]
    # The drone would stick out above everything that has been seen.
    assert columns_level_with(solid, free, 0.0, SQUARE, 1.8, 0.34, 0.25)[1].all()
    assert columns_level_with(solid, free, 0.0, SQUARE, 9.0, 0.34, 0.25)[1].all()


def test_keeps_away_from_something_only_the_camera_sees():
    grid = two_rooms()
    extra = extra_walls(grid, np.array([(40, 30), (500, 2), (-1, 3)]))      # two are off the map
    assert extra.sum() == 1
    cost = safety_map(grid, SQUARE, 0.44, 0.9, extra=extra)
    assert cost[40, 30] == cost[40, 38] == BLOCKED
    assert cost[40, 39] < BLOCKED


def test_blurry_doorposts_do_not_close_a_doorway():
    grid = two_rooms(21)
    blurry = extra_walls(grid, np.array([(30, 60), (50, 60), (20, 59), (20, 61)]))
    assert not blurry.any()
    # Something standing in the doorway does close it.
    post = extra_walls(grid, np.array([(40, 60)]))
    assert not rooms_connected(safety_map(grid, SQUARE, 0.44, 0.9, extra=post))


def test_hidden_places_are_not_free_but_are_not_walls_either():
    grid = two_rooms()
    hidden = np.zeros(grid.shape, bool)
    hidden[:, 90:] = True
    hidden[40, 30] = True               # one missed square
    cost = safety_map(grid, SQUARE, 0.44, 0.9, hidden=hidden)
    assert cost[40, 100] == cost[40, 85] == HIDDEN
    assert 0 <= cost[40, 80] < BLOCKED
    assert cost[40, 118] == BLOCKED     # too close to a real wall
    assert cost[40, 30] == 0
