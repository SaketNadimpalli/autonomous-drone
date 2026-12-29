"""
Work out where the drone can safely fly on a map. Only maths here, no ROS.

The planner treats the drone as a single point. To make that safe, every wall is grown by the
drone's size: if the centre stays off the grown walls, the propellers stay off the real ones.

Squares that are left get a cost, high next to the grown walls and falling to zero further
out. The planner looks for the cheapest route, so it keeps its distance where there is room,
but still goes through a doorway when it has to.

The lidar only sees one flat slice of the house. The 3D map fills in the rest, so there is a
safety map for each flying height, made of:

    what the lidar sees: walls, taken to reach from the floor to the ceiling
    solid cubes that are level with some part of the drone at that height
    cubes the camera has not seen yet: the drone must look there before it flies there
"""
import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt, label

WALL = 65           # map values above this are walls, out of 100
UNKNOWN = -1        # map value for places the lidar has not seen
HIDDEN = -2         # free for all the lidar knows, but the camera has not looked there yet
BLOCKED = 100       # the drone must not go here
HIGHEST = 90        # cost of a free square right next to a blocked one


def drop_specks(unknown, smallest):
    """Ignore tiny unseen patches in open space. They are gaps between lidar beams."""
    patches, _ = label(unknown)
    sizes = np.bincount(patches.ravel())
    return unknown & (sizes[patches] >= smallest)


def columns_level_with(solid, free, bottom, size, height, below, above):
    """
    Look only at the cubes the drone would be level with at this height.

    solid and free say what is known about each cube, as arrays of (x, y, z). bottom is the
    height of the lowest cubes. Return two arrays of (x, y): is any of those cubes solid, and
    has any of them not been seen.
    """
    # A tiny bit is taken off, so that a cube that only just touches does not count.
    first = int(np.floor((height - below - bottom) / size + 1e-6))
    last = int(np.ceil((height + above - bottom) / size - 1e-6))
    inside = slice(max(first, 0), max(last, 0))
    unseen = ~(solid[:, :, inside] | free[:, :, inside]).all(axis=2)
    if first < 0 or last > solid.shape[2]:
        unseen[:] = True            # some of it is above or below everything seen so far
    return solid[:, :, inside].any(axis=2), unseen


def extra_walls(grid, squares):
    """
    Mark the squares, given as rows of (row, column), that the lidar has not already marked.

    Squares touching a lidar wall are left out. They are nearly always the same wall, seen less
    sharply by the camera, and would make doorways look narrower than they are.
    """
    extra = np.zeros(grid.shape, bool)
    inside = ((squares >= 0) & (squares < grid.shape)).all(axis=1)
    extra[tuple(squares[inside].T)] = True
    return extra & ~binary_dilation(grid > WALL, np.ones((3, 3), bool))


def safety_map(grid, resolution, clearance, comfort, speck=0.1, extra=None,
               hidden=None):
    """
    Turn a map into flying costs: 0 to 90 where the drone fits, 100 where it does not.

    clearance: m, how close the drone's centre may get to a wall or an unseen place
    comfort:   m, from this distance on, being further away is no better
    speck:     m2, unseen patches smaller than this are ignored
    extra:     True for squares with something solid that is not on the map
    hidden:    True for squares the camera still has to look at

    Unseen places stay -1. Squares that are only too close to a hidden one are -2.
    """
    grid = np.asarray(grid)
    unknown = drop_specks(grid == UNKNOWN, speck / resolution ** 2)
    danger = (grid > WALL) | unknown
    if extra is not None:
        danger |= extra
    # Outside the map is unseen too, so add an edge of danger before measuring.
    distance = distance_transform_edt(~np.pad(danger, 1, constant_values=True)) * resolution
    distance = distance[1:-1, 1:-1]
    solid = distance < clearance
    if hidden is not None:
        hidden = drop_specks(hidden & ~danger, speck / resolution ** 2)
        if hidden.any():
            distance = np.minimum(distance, distance_transform_edt(~hidden) * resolution)

    # 1 right at the clearance, 0 at the comfort distance. Squared, so it falls off quickly.
    closeness = np.clip((comfort - distance) / (comfort - clearance), 0.0, 1.0)
    cost = np.rint(HIGHEST * closeness ** 2).astype(np.int8)
    cost[distance < clearance] = HIDDEN
    cost[solid] = BLOCKED
    cost[unknown] = UNKNOWN
    return cost
