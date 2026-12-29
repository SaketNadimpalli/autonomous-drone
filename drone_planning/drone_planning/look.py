"""
Choose where to stand to look at a place the camera has not seen yet. Only maths here, no ROS.

The camera looks straight ahead and only sees a little up and down. To see a place much higher or
lower than itself, the drone has to stand further away:

    distance = difference in height / tan(half the camera's view)

Squares are (layer, row, column), as in astar.py.
"""
import math

import numpy as np
from scipy.ndimage import label


def hidden_part(squares, cost, hidden, reach):
    """Return the first hidden squares of a route: those up to reach squares from the first."""
    found = [s for s in squares if cost[s] == hidden]
    return [s for s in found if math.dist(s[1:], found[0][1:]) <= reach]


def clear_view(cost, a, b, blocked, unseen):
    """
    Return True if nothing solid is on the line between two (row, column) squares.

    The map's blocked squares also cover the room the drone needs, so this is on the safe side.
    """
    r, c = np.rint(np.linspace(a, b, int(2 * math.dist(a, b)) + 2)).astype(int).T
    line = cost[r, c]
    return not ((line == blocked) | (line == unseen)).any()


def choose_spot(cost, price, start, target, nearest, farthest, tried, blocked, unseen):
    """
    Return the closest square to look at the target from, or None.

    It is in the drone's own layer, and the drone can fly there through places it has seen.
    nearest and farthest are its distance from the target. Spots within a few squares of one that
    was tried before are left out.
    """
    layer = start[0]
    areas, _ = label(np.isfinite(price[layer]))
    spots = np.argwhere(areas == areas[start[1:]])
    away = np.hypot(*(spots - target[1:]).T)
    spots = spots[(away >= nearest) & (away <= farthest)]
    for old in tried:
        spots = spots[np.hypot(*(spots - old[1:]).T) > 6]
    order = np.argsort(np.hypot(*(spots - start[1:]).T), kind='stable')
    # Neighbouring squares see much the same, so trying some of them is enough.
    for r, c in spots[order[::5]].tolist():
        if clear_view(cost[layer], (r, c), target[1:], blocked, unseen):
            return layer, r, c
    return None
