"""
Find the cheapest route through a stack of safety maps with A*. Only maths here, no ROS.

A* keeps a list of squares it could try next, and always takes the most promising one:

    cost of getting there so far  +  the least it could still cost to reach the goal

The first part alone would search in every direction (that is Dijkstra's algorithm). The
second part, the heuristic, pulls the search towards the goal. It is the distance in a clear,
open room, so it is never too high. That is what guarantees the route is the cheapest one.

Squares are (layer, row, column). Each layer is the map for one flying height, so changing layer
means climbing or sinking. "rise" is the cost of moving one layer, measured in squares: it is
the real distance, times how much a metre of climbing should cost compared with a metre along.
"""
import heapq
import math

import numpy as np
from scipy.ndimage import label

DIAGONAL = math.sqrt(2)
MOVES = [(0, 1, 1.0), (1, 0, 1.0), (0, -1, 1.0), (-1, 0, 1.0),
         (1, 1, DIAGONAL), (1, -1, DIAGONAL), (-1, 1, DIAGONAL), (-1, -1, DIAGONAL)]


def square_prices(cost, wall_penalty):
    """
    Turn safety map values into the price of crossing one square. Blocked is inf.

    Open space is 1. Next to a blocked square it is about 1 + wall_penalty, so the route goes
    up to that many times further to keep away from walls.
    """
    cost = np.asarray(cost, float)
    price = 1.0 + wall_penalty * cost / 100.0
    price[(cost < 0) | (cost >= 100)] = np.inf
    return price


def least_distance(a, b, rise):
    """Return the least that any way between two squares costs, with only 45 degree turns."""
    down, across = abs(a[1] - b[1]), abs(a[2] - b[2])
    return max(down, across) + (DIAGONAL - 1) * min(down, across) + rise * abs(a[0] - b[0])


def neighbours(price, square, rise):
    """Yield each square the drone can move to from this one, and what the move costs."""
    layer, r, c = square
    flat = price[layer]
    here = flat[r][c]
    for dr, dc, length in MOVES:
        nr, nc = r + dr, c + dc
        if not (0 <= nr < len(flat) and 0 <= nc < len(flat[0])) or flat[nr][nc] == math.inf:
            continue
        # No squeezing diagonally past the corner of a blocked square.
        if dr and dc and (flat[r][nc] == math.inf or flat[nr][c] == math.inf):
            continue
        yield (layer, nr, nc), length * (here + flat[nr][nc]) / 2
    # Straight up or down.
    for other in (layer - 1, layer + 1):
        if 0 <= other < len(price) and price[other][r][c] != math.inf:
            yield (other, r, c), rise * (here + price[other][r][c]) / 2


def find_route(price, start, goal, rise):
    """Return the cheapest list of squares from start to goal, or None if there is none."""
    if not (np.isfinite(price[start]) and np.isfinite(price[goal])):
        return None
    price = price.tolist()              # plain lists are much quicker to read one by one
    best = {start: 0.0}                 # cheapest known way to each square
    came_from = {}
    finished = set()
    to_try = [(least_distance(start, goal, rise), start)]
    while to_try:
        _, here = heapq.heappop(to_try)
        if here == goal:
            route = [here]
            while here in came_from:
                here = came_from[here]
                route.append(here)
            return route[::-1]
        if here in finished:
            continue                    # an old entry: we found a cheaper way since
        finished.add(here)
        for there, step in neighbours(price, here, rise):
            total = best[here] + step
            if total < best.get(there, math.inf):
                best[there] = total
                came_from[there] = here
                heapq.heappush(to_try, (total + least_distance(there, goal, rise), there))
    return None


def joined(price, a, b):
    """Return True if there is any way between two squares. Much quicker than a search."""
    # Only moves along, across and up count. A diagonal needs two of those free anyway.
    areas, _ = label(np.isfinite(price))
    return areas[a] == areas[b] != 0


def costs_from(price, start, rise):
    """
    Return the cost of the cheapest route from start to every square. No way there is inf.

    This is find_route without a goal to pull it along (Dijkstra's algorithm). It is slower
    than one route, but much quicker than a route to every square.
    """
    costs = np.full(price.shape, np.inf)
    if not np.isfinite(price[start]):
        return costs
    price = price.tolist()
    best = {start: 0.0}
    to_try = [(0.0, start)]
    while to_try:
        cost, here = heapq.heappop(to_try)
        if cost > best[here]:
            continue
        costs[here] = cost
        for there, step in neighbours(price, here, rise):
            if cost + step < best.get(there, math.inf):
                best[there] = cost + step
                heapq.heappush(to_try, (cost + step, there))
    return costs


def line_price(price, a, b, rise):
    """
    Return the price of flying straight from a to b. It is inf if anything is in the way.

    Between two layers both must be free, because the drone is partly level with each.
    """
    length = math.hypot(rise * (a[0] - b[0]), a[1] - b[1], a[2] - b[2])
    points = np.linspace(a, b, max(2, int(length * 4) + 1))     # four checks per square
    r, c = np.rint(points[:, 1:]).astype(int).T
    # Flying level a little off the middle of a layer still counts as in that layer.
    height = points[:, 0]
    if np.ptp(height) < 0.5 and round(a[0]) == round(b[0]):
        height = np.rint(height)
    below = np.clip(np.floor(height), 0, len(price) - 1).astype(int)
    above = np.clip(np.ceil(height), 0, len(price) - 1).astype(int)
    return length * np.maximum(price[below, r, c], price[above, r, c]).mean()


def straighten(price, route, rise):
    """
    Replace the small zigzags with straight lines, and return only the corners.

    A* can only turn in 45 degree steps. A straight line is used where it costs no more, so
    this never trades a safe route for a shorter one near a wall.
    """
    corners = [route[0]]
    here = 0
    while here < len(route) - 1:
        reach, so_far = here + 1, 0.0
        for there in range(here + 1, len(route)):
            so_far += line_price(price, route[there - 1], route[there], rise)
            if line_price(price, route[here], route[there], rise) <= so_far * 1.01:
                reach = there
            elif there - reach > 20:
                break                   # it will not get better: 1 m without a good line
        corners.append(route[reach])
        here = reach
    return corners


def nearest_free(price, square, reach, rise):
    """
    Return the closest square the drone may be in, up to this many squares away.

    Here rise is the real height of a layer, in squares.
    """
    free = np.argwhere(np.isfinite(price))
    if len(free) == 0:
        return None
    distance = np.linalg.norm((free - square) * (rise, 1, 1), axis=1)
    i = int(np.argmin(distance))
    return tuple(int(v) for v in free[i]) if distance[i] <= reach else None
