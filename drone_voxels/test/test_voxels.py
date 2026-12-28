"""Look at a make-believe wall with a make-believe camera, and check the map."""
from drone_voxels.voxels import VoxelGrid
import numpy as np

LENS = (100.0, 100.0, 80.0, 60.0)
SHAPE = (120, 160)
# The camera's axes (x right, y down, z forward) when it looks along the map's x.
AHEAD = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
LEFT = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]]) @ AHEAD
EYE = (0.02, 0.01, 1.0)


def wall(distance):
    return np.full(SHAPE, distance, np.float32)


def seen(images, turn=AHEAD):
    grid = VoxelGrid()
    for image in images:
        grid.update(image, LENS, turn, EYE)
    return grid


def test_a_wall_is_solid_the_way_to_it_is_free_and_behind_it_is_unknown():
    grid = seen([wall(2.0)])
    assert np.sign(grid.look_up([(2.02, 0, 1), (2.02, 1, 1.5)])).tolist() == [1, 1]
    assert np.sign(grid.look_up([(0.5, 0, 1), (1.9, 1, 1.5)])).tolist() == [-1, -1]
    assert grid.look_up([(2.3, 0, 1), (-1, 0, 1), (1, 3, 1), (50, 0, 0)]).tolist() == [0] * 4
    assert abs(grid.solid()[:, 0] - 2.02).max() <= 0.026


def test_the_camera_can_look_another_way():
    grid = seen([wall(2.0)], LEFT)
    assert grid.look_up([(0, 2.01, 1)])[0] > 0
    assert grid.look_up([(0, 1, 1)])[0] < 0


def test_right_and_down_in_the_image_are_right_and_down_on_the_map():
    image = wall(np.inf)
    image[80:, 100:] = 2.0          # only the bottom right corner
    solid = seen([image]).solid()
    assert len(solid) and (solid[:, 1] < 0).all() and (solid[:, 2] < 1).all()


def test_no_echo_means_free_but_no_reading_means_nothing():
    assert seen([wall(np.inf)]).look_up([(3.5, 0, 1)])[0] < 0
    assert not seen([wall(np.nan)]).score.any()
    assert not seen([wall(-np.inf)]).score.any()


def test_a_wall_further_than_the_limit_is_not_drawn():
    grid = seen([wall(6.0)])
    assert len(grid.solid()) == 0
    assert grid.look_up([(3.5, 0, 1)])[0] < 0


def test_one_bad_image_is_outvoted():
    grid = seen([wall(2.0)] * 5 + [wall(1.0)] + [wall(2.0)] * 5)
    assert grid.look_up([(1.02, 0, 1)])[0] < 0
    assert grid.look_up([(2.02, 0, 1)])[0] > 0


def test_something_moved_away_disappears():
    grid = seen([wall(2.0)] * 50 + [wall(3.0)] * 20)
    assert grid.look_up([(2.02, 0, 1)])[0] < 0
    assert grid.look_up([(3.02, 0, 1)])[0] > 0


def test_growing_keeps_what_was_there():
    grid = seen([wall(2.0)])
    before = grid.solid()
    grid.update(wall(2.0), LENS, AHEAD, (-20.0, 30.0, 4.0))
    after = {tuple(p) for p in grid.solid().round(3)}
    assert {tuple(p) for p in before.round(3)} <= after
    assert len(after) > len(before)
