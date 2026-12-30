"""Check that glass ends up on the right squares of a map."""
from drone_msgs.msg import Glass
from drone_planning import grid
from geometry_msgs.msg import Point
from nav_msgs.msg import MapMetaData
import numpy as np
from scipy.ndimage import label


def info():
    found = MapMetaData(resolution=0.05, width=60, height=40)
    found.origin.position.x, found.origin.position.y = -1.0, -1.0
    return found


def pane(a, b):
    return Glass(starts=[Point(x=a[0], y=a[1])], ends=[Point(x=b[0], y=b[1])])


def test_straight_wall():
    found = grid.wall_squares(info(), (0.025, 0.025), (0.225, 0.025))
    assert found.tolist() == [[20, c] for c in range(20, 25)]


def test_glass_closes_a_gap_it_does_not_quite_fill():
    values = np.zeros((40, 60), np.int8)
    values[20] = 100
    values[20, 20:40] = 0               # an opening from x = 0 to 1
    # Up to 0.2 m off in both directions.
    grid.add_glass(values, info(), pane((0.2, 0.2), (1.2, 0.2)))
    assert label(values < 65)[1] == 2


def test_slanted_glass_has_no_holes():
    values = np.zeros((40, 60), np.int8)
    grid.add_glass(values, info(), pane((-1.0, -1.0), (2.0, 1.0)))
    assert label(values < 65)[1] == 2


def test_glass_off_the_map_does_no_harm():
    values = np.zeros((40, 60), np.int8)
    grid.add_glass(values, info(), pane((8.0, 8.0), (9.0, 8.0)))
    grid.add_glass(values, info(), None)
    assert not values.any()


def test_glass_only_counts_on_its_own_floor():
    values = np.zeros((40, 60), np.int8)
    glass = pane((-1.0, 0.0), (2.0, 0.0))
    grid.add_glass(values, info(), glass, level=2.7)
    assert not values.any()
    glass.starts[0].z = glass.ends[0].z = 2.6
    grid.add_glass(values, info(), glass, level=2.7)
    assert values.any()
