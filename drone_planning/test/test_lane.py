"""Check that the lane joins two floors, and only over the stairs."""
import math

from drone_planning.astar import find_route, joined, square_prices
from drone_planning.lane import Lane
from drone_planning.safety import BLOCKED
import numpy as np
import pytest

SIZE = 0.05
HEIGHTS = 0.8 + 0.2 * np.arange(20)


def places(rows, columns):
    x, y = (np.arange(n) * SIZE + SIZE / 2 for n in (columns, rows))
    return np.stack(np.meshgrid(x, y), axis=2).reshape(-1, 2)


@pytest.mark.parametrize('foot, head', [
    ((2.0, 1.0), (2.0, 4.25)),          # along the squares
    ((1.5, 1.0), (1.9, 4.2)),           # a little turned, like every real map
    ((3.6, 3.7), (1.2, 1.5))])          # slanted
def test_lane_joins_the_floors(foot, head):
    lane = Lane((*foot, 0.0), (*head, 2.7), 1.0, 0.7, 1.2)
    cost = np.full((len(HEIGHTS), 110, 100), BLOCKED, np.int8)
    lane.paint(cost, HEIGHTS, places(110, 100))
    price = square_prices(cost, 4.0)
    below, above = lane.ends()

    def square(place, height):
        return (int(np.abs(HEIGHTS - height).argmin()), int(place[1] / SIZE), int(place[0] / SIZE))
    start, goal = square(below, 1.2), square(above, 3.9)
    assert joined(price, start, goal)
    route = find_route(price, start, goal, 8.0)
    for layer, r, c in route:
        along, aside = lane.along([((c + 0.5) * SIZE, (r + 0.5) * SIZE)])
        assert abs(aside[0]) <= 0.06
        # Never much lower or higher than the lane: the steps are below, the ceiling is above.
        assert abs(HEIGHTS[layer] - lane.height(along)[0]) <= 0.26


def test_beside():
    lane = Lane((0.0, 0.0, 0.0), (0.0, 3.0, 2.7), 1.0, 0.7, 1.2)
    assert lane.beside([(0.3, 1.0), (0.5, 1.0), (0.0, -1.0), (-0.3, 3.5)], 0.44).tolist() == [
        True, False, False, True]


def test_railings_keep_the_drone_from_cutting_the_corner():
    lane = Lane((0.0, 0.0, 0.0), (0.0, 3.0, 2.7), 1.0, 0.7, 1.2)
    assert len(lane.railings(0.0)) == 2
    assert len(lane.railings(2.7)) == 3
    assert lane.railings(5.4) == []
    (ax, ay), (bx, by) = lane.railings(0.0)[0]
    assert (ax, ay, bx, by) == pytest.approx((-0.5, 0.0, -0.5, 3.0))


def test_only_what_it_would_touch_is_in_the_way():
    lane = Lane((0.0, 0.0, 0.0), (0.0, 3.0, 2.7), 1.0, 0.7, 1.2)
    # A box on the stairs, the edge of the floor beside them, and a chair elsewhere.
    assert lane.in_the_way([(0.2, 1.0), (0.47, 1.0), (2.0, 1.0)], 0.39).tolist() == [
        True, False, True]


def test_it_faces_along_the_stairs():
    lane = Lane((0.0, 0.0, 0.0), (0.0, 3.0, 2.7), 1.0, 0.7, 1.2)
    assert lane.facing(1.2) == pytest.approx(math.pi / 2)
    assert math.sin(lane.facing(-1.2)) == pytest.approx(-1.0)


def test_it_does_not_climb_before_the_stairs():
    cost = np.zeros((len(HEIGHTS), 100, 40), np.int8)
    Lane((1.0, 1.5, 0.0), (1.0, 4.0, 2.7), 1.0, 0.7, 1.2).paint(cost, HEIGHTS, places(100, 40))
    row, column = 24, 20                        # 0.3 m before the first step
    assert cost[(HEIGHTS > 1.5) & (HEIGHTS < 2.7)][:, row, column].min() == 90
    assert cost[np.abs(HEIGHTS - 1.2) < 0.01][0, row, column] < 90
    assert cost[:, 5, column].max() == 0        # further away nothing changes


def test_it_does_not_fly_over_the_lane():
    """The room is free up to 2 m, so it could climb there and fly level over the first steps."""
    cost = np.zeros((len(HEIGHTS), 100, 40), np.int8)
    lane = Lane((1.0, 1.5, 0.0), (1.0, 4.0, 2.7), 1.0, 0.7, 1.2)
    lane.paint(cost, HEIGHTS, places(100, 40))
    on_steps = 32                               # 0.1 m past the first step
    assert cost[(HEIGHTS > 1.6) & (HEIGHTS < 2.7)][:, on_steps, 20].min() == 100
    assert cost[np.abs(HEIGHTS - 1.2) < 0.01][0, on_steps, 20] < 100
    assert cost[HEIGHTS > 2.7][:, on_steps, 20].max() == 0      # upstairs is not changed
