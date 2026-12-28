"""
Work out where the drone can safely fly on a map. Only maths here, no ROS.

The planner treats the drone as a single point. To make that safe, every wall is grown by the
drone's size: if the centre stays off the grown walls, the propellers stay off the real ones.

Squares that are left get a cost, high next to the grown walls and falling to zero further
out. The planner looks for the cheapest route, so it keeps its distance where there is room,
but still goes through a doorway when it has to.
"""
import numpy as np
from scipy.ndimage import distance_transform_edt, label

WALL = 65           # map values above this are walls, out of 100
UNKNOWN = -1        # map value for places the lidar has not seen
BLOCKED = 100       # the drone must not go here
HIGHEST = 90        # cost of a free square right next to a blocked one


def drop_specks(unknown, smallest):
    """Ignore tiny unseen patches in open space. They are gaps between lidar beams."""
    patches, _ = label(unknown)
    sizes = np.bincount(patches.ravel())
    return unknown & (sizes[patches] >= smallest)


def safety_map(grid, resolution, clearance, comfort, speck=0.1):
    """
    Turn a map into flying costs: 0 to 90 where the drone fits, 100 where it does not.

    clearance: m, how close the drone's centre may get to a wall or an unseen place
    comfort:   m, from this distance on, being further away is no better
    speck:     m2, unseen patches smaller than this are ignored

    Unseen places stay -1.
    """
    grid = np.asarray(grid)
    unknown = drop_specks(grid == UNKNOWN, speck / resolution ** 2)
    danger = (grid > WALL) | unknown
    # Outside the map is unseen too, so add an edge of danger before measuring.
    distance = distance_transform_edt(~np.pad(danger, 1, constant_values=True)) * resolution
    distance = distance[1:-1, 1:-1]

    # 1 right at the clearance, 0 at the comfort distance. Squared, so it falls off quickly.
    closeness = np.clip((comfort - distance) / (comfort - clearance), 0.0, 1.0)
    cost = np.rint(HIGHEST * closeness ** 2).astype(np.int8)
    cost[distance < clearance] = BLOCKED
    cost[unknown] = UNKNOWN
    return cost
