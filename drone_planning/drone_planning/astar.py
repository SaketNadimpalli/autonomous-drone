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


def neighbours(price, square):
    """Yield each square the drone can move to from this one, and what the move costs."""
    r, c = square
    for dr, dc, length in MOVES:
        nr, nc = r + dr, c + dc
        if not (0 <= nr < len(price) and 0 <= nc < len(price[0])) or price[nr][nc] == math.inf:
            continue
        # No squeezing diagonally past the corner of a blocked square.
        if dr and dc and (price[r][nc] == math.inf or price[nr][c] == math.inf):
            continue
        yield (nr, nc), length * (price[r][c] + price[nr][nc]) / 2


def find_route(price, start, goal):
    """Return the cheapest list of squares from start to goal, or None if there is none."""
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
        for there, step in neighbours(price, here):
            total = best[here] + step
            if total < best.get(there, math.inf):
                best[there] = total
                came_from[there] = here
                heapq.heappush(to_try, (total + least_distance(there, goal), there))
    return None


def costs_from(price, start):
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
        for there, step in neighbours(price, here):
            if cost + step < best.get(there, math.inf):
                best[there] = cost + step
                heapq.heappush(to_try, (cost + step, there))
    return costs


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
