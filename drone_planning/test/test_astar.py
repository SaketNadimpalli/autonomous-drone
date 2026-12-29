"""
Check A* on small maps, where the best route is known or can be worked out another way.

The first tests use a single layer, and the ones at the end a stack of them.
"""
import math

from drone_planning import astar
from drone_planning.astar import square_prices
import numpy as np
import pytest

RISE = 6.0


def flat(squares):
    return squares and [s[1:] for s in squares]


def find_route(price, start, goal):
    return flat(astar.find_route(price[None], (0, *start), (0, *goal), RISE))


def costs_from(price, start):
    return astar.costs_from(price[None], (0, *start), RISE)[0]


def line_price(price, a, b):
    return astar.line_price(price[None], (0, *a), (0, *b), RISE)


def straighten(price, route):
    return flat(astar.straighten(price[None], [(0, *s) for s in route], RISE))


def nearest_free(price, square, reach):
    found = astar.nearest_free(price[None], (0, *square), reach, RISE)
    return found and found[1:]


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


def cheapest_in_3d_by_brute_force(price, start, goal):
    """Relax every move over and over until nothing changes."""
    best = {start: 0.0}
    changed = True
    while changed:
        changed = False
        for here, cost in list(best.items()):
            for there, step in every_move(price, here):
                if cost + step < best.get(there, math.inf) - 1e-9:
                    best[there] = cost + step
                    changed = True
    return best.get(goal, math.inf)


def every_move(price, here):
    layer, r, c = here
    for there in np.argwhere(np.isfinite(price)):
        up, dr, dc = (abs(int(v)) for v in there - here)
        if (up, dr, dc) == (1, 0, 0):
            length = RISE
        elif up == 0 and max(dr, dc) == 1:
            corners = price[layer, r, there[2]] + price[layer, there[1], c]
            if dr and dc and not np.isfinite(corners):
                continue
            length = math.hypot(dr, dc)
        else:
            continue
        yield tuple(int(v) for v in there), length * (price[here] + price[tuple(there)]) / 2


@pytest.mark.parametrize('seed', range(8))
def test_route_in_3d_is_the_cheapest_there_is(seed):
    random = np.random.default_rng(seed)
    cost = random.integers(0, 91, (3, 6, 6))
    cost[random.random(cost.shape) < 0.4] = 100
    cost[0, 0, 0] = cost[2, 5, 5] = 0
    price = square_prices(cost, 4.0)
    best = cheapest_in_3d_by_brute_force(price, (0, 0, 0), (2, 5, 5))
    route = astar.find_route(price, (0, 0, 0), (2, 5, 5), RISE)
    assert astar.joined(price, (0, 0, 0), (2, 5, 5)) == (route is not None)
    assert astar.costs_from(price, (0, 0, 0), RISE)[2, 5, 5] == pytest.approx(best)
    if route is None:
        assert best == math.inf
    else:
        moves = [dict(every_move(price, a))[b] for a, b in zip(route, route[1:])]
        assert sum(moves) == pytest.approx(best)


def wall_with_a_gap(gap):
    """Three layers with a wall across the lowest two, and a gap in it at this column."""
    cost = np.zeros((3, 9, 60))
    cost[:2, 4, :] = 100
    cost[:2, 4, gap] = 0
    return square_prices(cost, 4.0)


def test_goes_over_or_round_whichever_is_cheaper():
    # Over costs two layers up and two down: 24 squares. Round costs the way to the gap and back.
    start, goal = (0, 0, 2), (0, 8, 2)
    assert {s[0] for s in astar.find_route(wall_with_a_gap(8), start, goal, RISE)} == {0}
    assert {s[0] for s in astar.find_route(wall_with_a_gap(50), start, goal, RISE)} == {0, 1, 2}


def test_slanted_lines_do_not_cut_through_things():
    price = wall_with_a_gap(50)
    route = astar.find_route(price, (0, 0, 2), (0, 8, 2), RISE)
    corners = astar.straighten(price, route, RISE)
    assert corners[0] == (0, 0, 2) and corners[-1] == (0, 8, 2)
    for a, b in zip(corners, corners[1:]):
        for layer, r, c in np.linspace(a, b, 200):
            assert np.isfinite(price[int(layer), round(r), round(c)])
            assert np.isfinite(price[math.ceil(layer), round(r), round(c)])
