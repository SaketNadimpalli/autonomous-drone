"""
Choose where to go next to see more of the house. Only maths here, no ROS.

An edge is a line of free squares next to unseen ones: the end of what the drone knows. (Other
books and papers call it a frontier.) Flying up to an edge shows what is behind it. When there
are no edges left to fly to, the whole house has been seen.

Squares are (row, column) pairs. The map is SLAM's, and price is the planner's.
"""
from dataclasses import dataclass
import math

from drone_planning.astar import costs_from
import numpy as np
from scipy import ndimage

WALL = 65               # map values from here up are walls
UNSEEN = -1
TOUCHING = np.ones((3, 3), bool)    # squares that touch at a corner belong together


@dataclass
class Edge:
    squares: np.ndarray     # its (row, column) pairs
    middle: tuple           # the square of the edge nearest to its centre
    view: tuple = None      # where to fly to, to look past it
    cost: float = math.inf  # of the route there, in squares


def cut(squares, longest):
    """
    Cut a long edge into pieces, by halving it across its longer side until it is short enough.

    One long edge can start right beside the drone and end two rooms away. Each piece gets its
    own place to look from and its own route, so the near end is not judged by the far one.
    """
    if len(squares) <= longest:
        return [squares]
    side = np.ptp(squares, axis=0).argmax()
    squares = squares[np.argsort(squares[:, side], kind='stable')]
    half = len(squares) // 2
    return cut(squares[:half], longest) + cut(squares[half:], longest)


def find_edges(grid, shortest, longest):
    """Return the edges of the seen area, in pieces. Lengths are in squares."""
    free = (grid >= 0) & (grid < WALL)
    beside_unseen = ndimage.binary_dilation(grid == UNSEEN)
    labels, count = ndimage.label(free & beside_unseen, TOUCHING)
    edges = []
    for part in range(1, count + 1):
        squares = np.argwhere(labels == part)
        if len(squares) < shortest:
            continue
        for piece in cut(squares, longest):
            gap = np.hypot(*(piece - piece.mean(axis=0)).T)
            edges.append(Edge(piece, tuple(int(v) for v in piece[gap.argmin()])))
    return edges


def leave_out_near_glass(grid, glass, reach):
    """
    Turn unseen squares up to reach squares from the glass into walls.

    The lidar gets nothing back from the sky, so in front of a window some squares stay unseen,
    however long the drone looks.
    """
    if glass.any():
        near = ndimage.distance_transform_edt(~glass) <= reach
        grid[near & (grid == UNSEEN)] = 100


def leave_out_other_side(grid, start):
    """
    Turn free squares into walls if no free squares join them to start.

    What the lidar sees through a window is on the map too, but the drone cannot get there, so it
    is not worth looking at. Unseen squares stay unseen.
    """
    free = (grid >= 0) & (grid < WALL)
    labels, _ = ndimage.label(free)
    if labels[start]:
        grid[free & (labels != labels[start])] = 100


def can_see(grid, a, b):
    """Return True if no wall is on the straight line between two squares."""
    steps = max(2, int(2 * math.dist(a, b)) + 1)
    r, c = np.rint(np.linspace(a, b, steps)).astype(int).T
    return not (grid[r, c] >= WALL).any()


def choose_view(grid, costs, edge, reach):
    """
    Set the place to look past an edge from: the closest the drone can get with a clear view.

    The edge itself is no good, because the drone must keep away from unseen places.
    """
    spots = np.argwhere(np.isfinite(costs))
    gap = np.hypot(*(spots - edge.middle).T)
    order = np.argsort(gap, kind='stable')
    for i in order[:np.searchsorted(gap[order], reach)]:
        spot = tuple(int(v) for v in spots[i])
        if can_see(grid, spot, edge.middle):
            edge.view, edge.cost = spot, float(costs[spot])
            return True
    return False


def rank_edges(grid, price, start, shortest, longest, reach, near):
    """
    Return the edges the drone can get to, best first.

    The best edge shows a lot for a short flight: its length divided by the cost of the route.
    "near" is added to every route, or else a tiny edge right beside the drone would always win.
    """
    costs = costs_from(price[None], (0, *start), rise=1)[0]     # a stack of one map
    edges = [e for e in find_edges(grid, shortest, longest) if choose_view(grid, costs, e, reach)]
    return sorted(edges, key=lambda e: len(e.squares) / (e.cost + near), reverse=True)


def still_there(edge, edges, share=0.3):
    """Return True if a good part of an edge is still an edge on a newer map."""
    if not edges:
        return False
    now = np.concatenate([e.squares for e in edges])
    gap = np.abs(np.asarray(edge.squares)[:, None] - now[None]).max(axis=2).min(axis=1)
    return (gap <= 1).mean() > share
