"""
Find the cheapest route across a safety map with A*. Only maths here, no ROS.

A* keeps a list of squares it could try next, and always takes the most promising one:

    cost of getting there so far  +  the least it could still cost to reach the goal

The first part alone would search in every direction (that is Dijkstra's algorithm). The
second part, the heuristic, pulls the search towards the goal. It is the distance in a clear,
open room, so it is never too high. That is what guarantees the route is the cheapest one.

Squares are (row, column) pairs.
"""
import heapq
import math

import numpy as np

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


def least_distance(a, b):
    """Return the shortest possible way between two squares, with only 45 degree turns."""
    down, across = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(down, across) + (DIAGONAL - 1) * min(down, across)


def find_route(price, start, goal):
    """Return the cheapest list of squares from start to goal, or None if there is none."""
    rows, columns = price.shape
    if not (np.isfinite(price[start]) and np.isfinite(price[goal])):
        return None
    price = price.tolist()              # plain lists are much quicker to read one by one
    best = {start: 0.0}                 # cheapest known way to each square
    came_from = {}
    finished = set()
    to_try = [(least_distance(start, goal), start)]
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
        r, c = here
        for dr, dc, length in MOVES:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < rows and 0 <= nc < columns) or price[nr][nc] == math.inf:
                continue
            # No squeezing diagonally past the corner of a blocked square.
            if dr and dc and (price[r][nc] == math.inf or price[nr][c] == math.inf):
                continue
            total = best[here] + length * (price[r][c] + price[nr][nc]) / 2
            if total < best.get((nr, nc), math.inf):
                best[nr, nc] = total
                came_from[nr, nc] = here
                heapq.heappush(to_try, (total + least_distance((nr, nc), goal), (nr, nc)))
    return None


def line_price(price, a, b):
    """Return the price of flying straight from a to b. It is inf if anything is in the way."""
    length = math.dist(a, b)
    points = np.linspace(a, b, max(2, int(length * 4) + 1))     # four checks per square
    r, c = np.rint(points).astype(int).T
    return length * price[r, c].mean()


def straighten(price, route):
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
            so_far += line_price(price, route[there - 1], route[there])
            if line_price(price, route[here], route[there]) <= so_far * 1.01:
                reach = there
            elif there - reach > 20:
                break                   # it will not get better: 1 m without a good line
        corners.append(route[reach])
        here = reach
    return corners


def nearest_free(price, square, reach):
    """Return the closest square the drone may be in, up to this many squares away."""
    r, c = np.nonzero(np.isfinite(price))
    if len(r) == 0:
        return None
    distance = np.hypot(r - square[0], c - square[1])
    i = int(np.argmin(distance))
    return (int(r[i]), int(c[i])) if distance[i] <= reach else None
