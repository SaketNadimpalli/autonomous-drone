"""Fly a make-believe drone over furniture, and check the height."""
import math
import random

from drone_height.track import HeightTrack
import pytest

DT = 0.02


def fly(height, surface, seconds, noise=0.0, speed_error=0.0, start=0.0):
    """
    Return the largest height error on a flight, and the track.

    height and surface give the true height, and the level of what is below, at a time.
    """
    random.seed(1)
    track = HeightTrack()
    track.rest(0.0, height(0.0) - surface(0.0), height(0.0) + start)
    worst = 0.0
    for i in range(1, int(seconds / DT)):
        t = i * DT
        climb = (height(t) - height(t - DT)) / DT + speed_error
        track.update(t, height(t) - surface(t) + random.gauss(0, noise), climb)
        worst = max(worst, abs(track.height - start - height(t)))
    return worst, track


def table(t):
    """Return the level below: a 75 cm table between 4 and 6 seconds."""
    return 0.75 if 4 < t < 6 else 0.0


def climb(t):
    return min(1.2, 0.2 + 0.5 * t)


def test_a_table_does_not_change_the_height():
    worst, track = fly(climb, table, 10)
    assert worst < 0.01
    assert track.surface == track.floor


def test_noise_and_a_wrong_speed_do_little():
    worst, _ = fly(climb, table, 10, noise=0.02, speed_error=0.1)
    assert worst < 0.06


def test_errors_do_not_add_up_over_many_tables():
    _, track = fly(climb, lambda t: 0.75 if t > 4 and int(t) % 2 else 0.0, 120,
                   noise=0.02, speed_error=0.1)
    assert abs(track.height - 1.2) < 0.06


def test_climbing_and_sinking_over_a_table():
    worst, _ = fly(lambda t: 1.5 + 0.3 * math.sin(t), table, 10)
    assert worst < 0.02


def test_one_bad_reading_is_ignored():
    worst, track = fly(climb, lambda t: 0.9 if 4 < t < 4 + DT else 0.0, 6)
    assert worst < 0.01
    assert track.surface == track.floor


def test_low_things_are_followed_but_only_while_above_them():
    # A 10 cm box is less than a jump, so it counts as the floor.
    worst, track = fly(climb, lambda t: 0.1 if 4 < t < 6 else 0.0, 10)
    assert worst == pytest.approx(0.1, abs=0.02)
    assert abs(track.height - 1.2) < 0.01


def test_standing_still_follows_px4_slowly():
    track = HeightTrack()
    track.rest(0.0, 0.2, 0.2)
    for i in range(1, 101):             # the motors start: 7 cm more, for 2 s
        track.rest(i * DT, 0.2, 0.27)
    assert track.height < 0.22
    for i in range(101, 3000):          # the barometer drifts by 15 cm, for a minute
        track.rest(i * DT, 0.2, 0.35)
    assert track.height == pytest.approx(0.35, abs=0.005)
    assert track.height - track.floor == pytest.approx(0.2)
