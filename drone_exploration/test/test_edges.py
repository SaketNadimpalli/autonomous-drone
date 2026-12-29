"""Check the choice of edges, and explore a make-believe house with a make-believe lidar."""
import math

from drone_exploration.edges import can_see, find_edges, rank_edges, still_there
from drone_planning.astar import find_route, nearest_free, square_prices
from drone_planning.safety import safety_map
import numpy as np

SQUARE = 0.05
SETTINGS = {'shortest': 6, 'longest': 30, 'reach': 60, 'near': 40}


def house():
    """Return a map of four rooms, 6 x 6 m, with a doorway between each two neighbours."""
    grid = np.zeros((121, 121), np.int8)
    grid[[0, 60, 120], :] = 100
    grid[:, [0, 60, 120]] = 100
    for a, b in ((20, 41), (80, 101)):
        grid[a:b, 60] = 0
        grid[60, a:b] = 0
    return grid


def look(truth, seen, place):
    """Add everything visible from a place to the seen map, like a 360 degree lidar."""
    for angle in np.linspace(0, 2 * math.pi, 1440, endpoint=False):
        steps = np.arange(0, 180, 0.5)
        r = np.rint(place[0] + steps * math.sin(angle)).astype(int)
        c = np.rint(place[1] + steps * math.cos(angle)).astype(int)
        inside = (r >= 0) & (r < truth.shape[0]) & (c >= 0) & (c < truth.shape[1])
        r, c = r[inside], c[inside]
        wall = np.flatnonzero(truth[r, c] >= 65)
        end = wall[0] + 1 if len(wall) else len(r)
        seen[r[:end], c[:end]] = truth[r[:end], c[:end]]


def test_no_edges_when_everything_is_seen():
    assert find_edges(house(), 6, 30) == []


def test_finds_the_edge_and_ignores_small_gaps():
    grid = np.zeros((40, 40), np.int8)
    grid[:, 30:] = -1
    grid[5, 5] = -1
    edges = find_edges(grid, 6, 99)
    assert len(edges) == 1
    assert edges[0].middle[1] == 29
    assert len(edges[0].squares) == 40


def test_the_near_end_of_a_long_edge_comes_first():
    grid = np.zeros((200, 40), np.int8)
    grid[:, 30:] = -1
    price = square_prices(safety_map(grid, SQUARE, 0.44, 0.9), 4.0)
    edges = rank_edges(grid, price, (15, 15), **SETTINGS)
    assert max(len(e.squares) for e in edges) <= 30
    assert sum(len(e.squares) for e in edges) == 200
    assert edges[0].view[0] < 40            # not at the middle of the whole edge, row 100


def test_cannot_see_through_walls():
    assert can_see(house(), (30, 30), (30, 90))         # through the doorway
    assert not can_see(house(), (50, 30), (50, 90))


def test_an_edge_that_was_looked_past_is_gone():
    grid = np.zeros((40, 40), np.int8)
    grid[:, 30:] = -1
    old = find_edges(grid, 6, 99)[0]
    assert still_there(old, find_edges(grid, 6, 99))
    grid[:, 30:36] = 0
    assert not still_there(old, find_edges(grid, 6, 99))


def test_explores_the_whole_house():
    truth = house()
    seen = np.full(truth.shape, -1, np.int8)
    place, flown = (30, 20), 0.0
    for _ in range(40):
        look(truth, seen, place)
        price = square_prices(safety_map(seen, SQUARE, 0.44, 0.9), 4.0)
        start = nearest_free(price[None], (0, *place), 10, rise=1)[1:]
        edges = rank_edges(seen, price, start, **SETTINGS)
        if not edges:
            break
        # Fly at most 0.5 m, then look again.
        route = find_route(price[None], (0, *start), (0, *edges[0].view), rise=1)[:11]
        route = [square[1:] for square in route]
        flown += sum(math.dist(a, b) for a, b in zip(route, route[1:])) * SQUARE
        assert len(route) > 1, 'stuck at an edge it cannot look past'
        place = route[-1]
    assert not edges
    assert (seen[truth == 0] == 0).mean() > 0.98
    assert flown < 20.0
