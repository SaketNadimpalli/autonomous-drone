"""Look for the steps in make-believe 3D maps of stairs."""
import math

from drone_floors.steps import find_steps
import numpy as np
import pytest

SIZE = 0.05
FEET = 0.24


def surface(x, y, z):
    """Return points on a flat box, 1 cm apart, from three (low, high) pairs."""
    return np.stack(np.meshgrid(*(np.arange(a, b + 0.005, 0.01) for a, b in (x, y, z))),
                    -1).reshape(-1, 3)


def stairs(turn=0.0, start=(1.0, 2.0), seen=14, wall=True):
    """Return the solid cubes of 14 steps of 0.25 m, 0.193 m high and 1 m wide, and the truth."""
    parts = [surface((-1.5, 0), (-0.8, 0.8), (0, 0))]
    for i in range(seen):
        parts.append(surface((i * 0.25, i * 0.25), (-0.5, 0.5), (i * 0.193, (i + 1) * 0.193)))
        if i < 7:           # the tops of higher steps cannot be seen from below
            parts.append(surface((i * 0.25, i * 0.25 + 0.25), (-0.5, 0.5),
                                 ((i + 1) * 0.193, (i + 1) * 0.193)))
    if wall:
        parts.append(surface((-1.5, 3.5), (-0.52, -0.52), (0, 2.5)))
    points = np.concatenate(parts)
    c, s = math.cos(turn), math.sin(turn)

    def place(x, y, z):
        return np.stack([start[0] + c * x - s * y, start[1] + s * x + c * y, z - FEET], -1)
    cubes = np.unique(np.floor(place(*points.T) / SIZE), axis=0)
    ends = (place(0.0, 0.0, FEET), place(13 * 0.25, 0.0, 2.7 + FEET))
    return (cubes + 0.5) * SIZE, ends


@pytest.mark.parametrize('turn', (0.0, 0.3, 1.6, -2.5))
def test_a_rough_ramp_lands_on_the_steps(turn):
    points, (foot, head) = stairs(turn)
    for dx, dy, ex, ey in ((0, 0, 0, 0), (0.2, -0.2, 0.2, 0.2), (-0.4, 0.3, 0.1, -0.3)):
        found = find_steps(points, SIZE, foot + (dx, dy, 0), head + (ex, ey, 0), 1.0, FEET)
        assert not isinstance(found, str), found
        assert found.foot == pytest.approx(foot, abs=0.05)
        assert found.head == pytest.approx(head, abs=0.05)
        assert found.count == 14


def test_the_top_may_be_out_of_view():
    points, (foot, head) = stairs(0.5, seen=9)
    found = find_steps(points, SIZE, foot + (0.1, 0.1, 0), head - (0.2, 0, 0), 1.0, FEET)
    assert found.head == pytest.approx(head, abs=0.08)


def test_no_stairs():
    floor = surface((0, 4), (0, 4), (-FEET, -FEET))
    wall = surface((2, 2), (0, 4), (-FEET, 2))
    boxes = surface((1, 1), (1, 2), (-FEET, 0)), surface((1.3, 1.3), (1, 2), (-FEET, 0.2))
    cubes = np.unique(np.floor(np.concatenate((floor, wall, *boxes)) / SIZE), axis=0)
    found = find_steps((cubes + 0.5) * SIZE, SIZE, (0.5, 1.5, 0), (3.5, 1.5, 2.7), 1.0, FEET)
    assert isinstance(found, str)
    assert isinstance(find_steps(np.zeros((0, 3)), SIZE, (0, 0, 0), (3, 0, 2.7), 1.0, FEET), str)


def test_a_ramp_pointing_the_wrong_way():
    points, (foot, head) = stairs(0.0)
    turned = foot + (0.0, 3.0, 2.7)
    assert isinstance(find_steps(points, SIZE, foot, turned, 1.0, FEET), str)
