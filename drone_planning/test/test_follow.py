"""Check the route following maths, and fly a simple make-believe drone round a corner."""
import math

from drone_planning.follow import (choose_carrot, point_at, progress, ramp, room_ahead,
                                   route_length, safe_speed, seen_from, turn_towards,
                                   velocity_towards)
import pytest

CORNER = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]


def test_places_along_a_route():
    assert route_length(CORNER) == 4.0
    assert point_at(CORNER, 3.0) == (2.0, 1.0)
    assert point_at(CORNER, 9.0) == (2.0, 2.0)
    assert progress(CORNER, (1.0, 0.3)) == pytest.approx(1.0)
    assert progress(CORNER, (2.5, 1.5)) == pytest.approx(3.5)


def test_carrot_is_only_put_where_the_way_is_clear():
    assert choose_carrot(CORNER, (1.8, 0.0), 0.6, lambda a, b: True) == pytest.approx((2.0, 0.4))
    # A wall on the inside of the corner: no going past the corner until the drone is there.
    carrot = choose_carrot(CORNER, (1.8, 0.0), 0.6, lambda a, b: b[1] == 0.0)
    assert carrot == pytest.approx((2.0, 0.0), abs=0.11)


@pytest.mark.parametrize('direction, room', [
    (0.0, 1.6),                     # straight at a point 2 m ahead
    (math.pi, math.inf),            # away from it
    (math.pi / 2, math.inf)])       # past it
def test_room_ahead(direction, room):
    assert room_ahead([(2.0, 0.0)], direction, 0.4) == pytest.approx(room)


def test_fits_through_a_doorway():
    posts = [(1.0, 0.5), (1.0, -0.5)]
    assert room_ahead(posts, 0.0, 0.4) == math.inf
    assert room_ahead(posts, 0.0, 0.6) < 1.0


def test_no_points_means_plenty_of_room():
    assert room_ahead([], 0.0, 0.4) == math.inf


def test_speed_turning_and_ramp():
    assert safe_speed(1.0, 0.5, 0.0) == 1.0
    assert safe_speed(-1.0, 0.5, 0.0) == 0.0
    speed = safe_speed(0.8, 0.5, 0.5)               # it needs exactly the 0.8 m it was given
    assert speed * 0.5 + speed**2 / (2 * 0.5) == pytest.approx(0.8)
    assert turn_towards(3.0, -3.0, 0.6) > 0         # the short way, past 180 degrees
    assert turn_towards(0.0, 1.0, 0.6) == 0.6
    assert ramp((0.0, 0.0), (1.0, 0.0), 0.1) == pytest.approx((0.1, 0.0))


def test_flies_round_a_corner_close_to_the_route():
    place, furthest = (0.0, 0.1), 0.0
    for _ in range(400):
        x, y = choose_carrot(CORNER, place, 0.6, lambda a, b: True)
        d = math.dist(place, (x, y))
        if d < 0.05:
            break
        place = (place[0] + 0.03 * (x - place[0]) / d, place[1] + 0.03 * (y - place[1]) / d)
        furthest = max(furthest, math.dist(place, point_at(CORNER, progress(CORNER, place))))
    assert math.dist(place, CORNER[-1]) < 0.1
    assert furthest < 0.25


def test_places_on_the_map_seen_from_the_drone():
    # The drone is at (1, 1) and looks along the map's y, so the map's x is to its right.
    seen = seen_from([(1.0, 3.0), (2.0, 1.0)], (1.0, 1.0), math.pi / 2)
    assert seen.ravel().tolist() == pytest.approx([2.0, 0.0, 0.0, -1.0])
    assert seen_from([], (0.0, 0.0), 0.0).shape == (0, 2)


def test_routes_can_climb():
    route = [(0.0, 0.0, 1.2), (3.0, 0.0, 1.2), (3.0, 0.0, 2.2)]
    assert route_length(route) == 4.0
    assert point_at(route, 3.5) == pytest.approx((3.0, 0.0, 1.7))
    assert progress(route, (3.1, 0.0, 1.9)) == pytest.approx(3.7)


def test_a_steep_way_is_flown_slower_but_still_straight():
    level = velocity_towards((0, 0, 1), (3, 4, 1), 0.5, 0.3)
    assert level == pytest.approx((0.3, 0.4, 0.0))
    steep = velocity_towards((0, 0, 1), (1, 0, 2), 0.6, 0.3)
    assert steep == pytest.approx((0.3, 0.0, 0.3))
    assert velocity_towards((0, 0, 2), (0, 0, 1), 0.6, 0.3) == pytest.approx((0, 0, -0.3))
    assert velocity_towards((0, 0, 1), (0, 0, 1), 0.6, 0.3) == (0.0, 0.0, 0.0)
