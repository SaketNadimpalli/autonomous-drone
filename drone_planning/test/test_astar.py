"""Check A* on small maps, where the best route is known or can be worked out another way."""
import math

from drone_planning.astar import (costs_from, find_route, line_price, nearest_free,
                                  square_prices, straighten)
import numpy as np
import pytest


def total(price, route):
    return sum(math.dist(a, b) * (price[a] + price[b]) / 2 for a, b in zip(route, route[1:]))


def cheapest_by_brute_force(price, start, goal):
    """Relax every square over and over until nothing changes. Slow, but simple."""
    best = np.full(price.shape, np.inf)
    best[start] = 0.0
    changed = True
    while changed:
        changed = False
        for r, c in np.argwhere(np.isfinite(price)):
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    a, b = r + dr, c + dc
                    if not (0 <= a < price.shape[0] and 0 <= b < price.shape[1]):
                        continue
                    if dr and dc and not np.isfinite(price[a, c] + price[r, b]):
                        continue
                    new = best[a, b] + math.hypot(dr, dc) * (price[r, c] + price[a, b]) / 2
                    if new < best[r, c] - 1e-9:
                        best[r, c] = new
                        changed = True
    return best[goal]


def test_straight_line_in_open_space():
    price = square_prices(np.zeros((10, 10)), 4.0)
    assert straighten(price, find_route(price, (5, 1), (5, 8))) == [(5, 1), (5, 8)]


@pytest.mark.parametrize('seed', range(12))
def test_route_is_the_cheapest_there_is(seed):
    random = np.random.default_rng(seed)
    cost = random.integers(0, 91, (14, 14))
    cost[random.random(cost.shape) < 0.3] = 100
    cost[0, 0] = cost[13, 13] = 0
    price = square_prices(cost, 4.0)
    route = find_route(price, (0, 0), (13, 13))
    best = cheapest_by_brute_force(price, (0, 0), (13, 13))
    assert costs_from(price, (0, 0))[13, 13] == pytest.approx(best)
    if route is None:
        assert best == math.inf
    else:
        assert total(price, route) == pytest.approx(best)


def test_goes_the_long_way_to_avoid_a_wall_unless_told_not_to():
    cost = np.zeros((9, 21))
    cost[4, 1:20] = 90          # a costly strip straight ahead, with open space around it
    careful = find_route(square_prices(cost, 4.0), (4, 0), (4, 20))
    hasty = find_route(square_prices(cost, 0.0), (4, 0), (4, 20))
    assert (4, 10) not in careful
    assert (4, 10) in hasty


def test_never_cuts_a_corner():
    cost = np.zeros((3, 3))
    cost[0, 1] = 100
    assert (1, 0) in find_route(square_prices(cost, 4.0), (0, 0), (1, 2))


@pytest.mark.parametrize('value', [100, -1])
def test_no_way_through_blocked_or_unseen_places(value):
    cost = np.zeros((5, 9))
    cost[:, 4] = value
    price = square_prices(cost, 4.0)
    assert find_route(price, (2, 0), (2, 8)) is None
    assert find_route(price, (2, 0), (2, 4)) is None


def test_straightened_route_stays_clear():
    cost = np.zeros((30, 30))
    cost[0:20, 14] = 100
    price = square_prices(cost, 4.0)
    route = find_route(price, (2, 2), (3, 27))
    corners = straighten(price, route)
    assert corners[0] == (2, 2) and corners[-1] == (3, 27)
    assert len(corners) < len(route) / 3
    assert all(np.isfinite(line_price(price, a, b)) for a, b in zip(corners, corners[1:]))


def test_nearest_free_square():
    cost = np.full((9, 9), 100)
    cost[4, 7] = 0
    price = square_prices(cost, 4.0)
    assert nearest_free(price, (4, 4), 5) == (4, 7)
    assert nearest_free(price, (4, 4), 2) is None
