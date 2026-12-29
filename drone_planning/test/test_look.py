"""Check that the drone finds a good spot to look from."""
import math

from drone_planning.astar import square_prices
from drone_planning.look import choose_spot, hidden_part
from drone_planning.safety import BLOCKED, HIDDEN, UNKNOWN
import numpy as np

START = (0, 20, 50)


def room():
    """Return two layers of a 2 x 5 m room. The upper one is hidden."""
    cost = np.zeros((2, 40, 100), np.int8)
    cost[1] = HIDDEN
    return cost


def choose(cost, start=START, target=(1, 20, 50), tried=()):
    price = square_prices(cost, 4.0)
    return choose_spot(cost, price, start, target, 25, 60, tried, BLOCKED, UNKNOWN)


def test_steps_back_just_far_enough():
    spot = choose(room())
    assert spot[0] == 0
    assert 25 <= math.dist(spot[1:], (20, 50)) < 28


def test_does_not_look_from_the_same_spot_again():
    first = choose(room())
    second = choose(room(), tried=[first])
    assert math.dist(first, second) > 6


def test_does_not_look_through_walls_or_cross_them():
    cost = room()
    cost[0, :, 40] = BLOCKED        # on the left, all the way across
    assert choose(cost)[2] > 50
    cost[0, :, 60] = BLOCKED        # and on the right: nowhere is far enough away
    assert choose(cost) is None


def test_first_hidden_part_of_a_route():
    cost = room()
    route = [(0, 20, 50), (1, 20, 50), (1, 20, 52), (1, 20, 90)]
    assert hidden_part(route, cost, HIDDEN, 10) == route[1:3]
