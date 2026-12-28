"""
Work out where the drone can safely fly on a map. Only maths here, no ROS.

The planner treats the drone as a single point. To make that safe, every wall is grown by the
drone's size: if the centre stays off the grown walls, the propellers stay off the real ones.

Squares that are left get a cost, high next to the grown walls and falling to zero further
out. The planner looks for the cheapest route, so it keeps its distance where there is room,
but still goes through a doorway when it has to.

The lidar only sees one flat slice of the house. Solid cubes from the 3D map fill in the rest: any
that are level with some part of the drone count as walls too.
"""
import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt, label

WALL = 65           # map values above this are walls, out of 100
UNKNOWN = -1        # map value for places the lidar has not seen
BLOCKED = 100       # the drone must not go here
HIGHEST = 90        # cost of a free square right next to a blocked one


def drop_specks(unknown, smallest):
    """Ignore tiny unseen patches in open space. They are gaps between lidar beams."""
    patches, _ = label(unknown)
    sizes = np.bincount(patches.ravel())
    return unknown & (sizes[patches] >= smallest)


def level_with(cubes, height, below, above):
    """Return the x and y of the solid cubes that the drone could hit at this height."""
    z = cubes[:, 2]
    return cubes[(z > height - below) & (z < height + above), :2]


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


def safety_map(grid, resolution, clearance, comfort, speck=0.1, extra=None):
    """
    Turn a map into flying costs: 0 to 90 where the drone fits, 100 where it does not.

    clearance: m, how close the drone's centre may get to a wall or an unseen place
    comfort:   m, from this distance on, being further away is no better
    speck:     m2, unseen patches smaller than this are ignored
    extra:     True for squares with something solid that is not on the map

    Unseen places stay -1.
    """
    grid = np.asarray(grid)
    unknown = drop_specks(grid == UNKNOWN, speck / resolution ** 2)
    danger = (grid > WALL) | unknown
    if extra is not None:
        danger |= extra
    # Outside the map is unseen too, so add an edge of danger before measuring.
    distance = distance_transform_edt(~np.pad(danger, 1, constant_values=True)) * resolution
    distance = distance[1:-1, 1:-1]

    # 1 right at the clearance, 0 at the comfort distance. Squared, so it falls off quickly.
    closeness = np.clip((comfort - distance) / (comfort - clearance), 0.0, 1.0)
    cost = np.rint(HIGHEST * closeness ** 2).astype(np.int8)
    cost[distance < clearance] = BLOCKED
    cost[unknown] = UNKNOWN
    return cost
