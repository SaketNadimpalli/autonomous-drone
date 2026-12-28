"""
Work out how to move along a route. Only maths here, no ROS.

The drone chases a point a little further along the route, like a donkey after a carrot. That
rounds off the corners. The carrot is only put where the drone can fly straight to it, so
rounding a corner never cuts through a wall.

Places are (x, y) in metres on the map. A route is a list of places.
"""
import math

import numpy as np


def progress(route, place):
    """Return how far along the route, in metres, the point nearest to this place is."""
    best, best_gap, done = 0.0, math.inf, 0.0
    for a, b in zip(route, route[1:]):
        length = math.dist(a, b)
        if length == 0.0:
            continue
        # How far along this piece the nearest point is: 0 is its start and 1 its end.
        part = ((place[0] - a[0]) * (b[0] - a[0]) + (place[1] - a[1]) * (b[1] - a[1])) / length**2
        part = min(1.0, max(0.0, part))
        gap = math.hypot(a[0] + part * (b[0] - a[0]) - place[0],
                         a[1] + part * (b[1] - a[1]) - place[1])
        if gap < best_gap:
            best, best_gap = done + part * length, gap
        done += length
    return best


def route_length(route):
    return sum(math.dist(a, b) for a, b in zip(route, route[1:]))


def point_at(route, distance):
    """Return the place this many metres along the route, or its end if that is sooner."""
    for a, b in zip(route, route[1:]):
        length = math.dist(a, b)
        if distance < length:
            part = distance / length
            return (a[0] + part * (b[0] - a[0]), a[1] + part * (b[1] - a[1]))
        distance -= length
    return route[-1]


def choose_carrot(route, place, reach, is_clear, shortest=0.15):
    """
    Return the furthest point ahead, up to reach, that the drone can fly straight to.

    is_clear(a, b) says if the straight line between two places is free. If none is, the
    carrot is very close, which keeps the drone on the route itself.
    """
    here = progress(route, place)
    ahead = reach
    while ahead > shortest:
        carrot = point_at(route, here + ahead)
        if is_clear(place, carrot):
            return carrot
        ahead -= 0.1
    return point_at(route, here + shortest)


def room_ahead(points, direction, radius):
    """
    Return how far the drone can move in a direction before it touches a lidar point.

    points is an array of (x, y) seen from the drone, and direction an angle in radians. Think
    of the drone as a disc sliding along: only points in its own width can be hit.
    """
    points = np.asarray(points, float).reshape(-1, 2)
    forward = points[:, 0] * math.cos(direction) + points[:, 1] * math.sin(direction)
    sideways = -points[:, 0] * math.sin(direction) + points[:, 1] * math.cos(direction)
    hit = (np.abs(sideways) < radius) & (forward > 0)
    if not hit.any():
        return math.inf
    # The front of a disc is curved, so it reaches points near its edges later.
    return float(np.min(forward[hit] - np.sqrt(radius**2 - sideways[hit]**2)))


def seen_from(points, place, heading):
    """Turn points on the map into points seen from the drone: x forward, y left."""
    c, s = math.cos(heading), math.sin(heading)
    x, y = (np.asarray(points, float).reshape(-1, 2) - place).T
    return np.stack([c * x + s * y, c * y - s * x], axis=1)


def safe_speed(distance, braking, delay):
    """
    Return the fastest speed from which the drone can still stop within a distance.

    It carries on for the delay before it starts to slow down, so the distance it needs is
    speed * delay + speed**2 / (2 * braking). This is that sum, solved for the speed.
    """
    lost = braking * delay
    return math.sqrt(lost**2 + 2 * braking * max(distance, 0.0)) - lost


def turn_towards(heading, target, fastest, gain=1.5):
    """Return the turn rate that takes the shorter way round to the target heading."""
    return min(fastest, max(-fastest, gain * math.remainder(target - heading, 2 * math.pi)))


def ramp(old, new, most):
    """Move a velocity towards a new one by at most this much, so the drone does not jerk."""
    change = math.dist(old, new)
    if change <= most:
        return new
    return tuple(a + (b - a) * most / change for a, b in zip(old, new))
