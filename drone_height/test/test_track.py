"""Fly a make-believe drone over furniture, and check the height."""
import math
import random

from drone_height.track import HeightTrack, STAIRS, steps_below, zone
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


FOOT, HEAD = (1.0, 0.0, 0.0), (1.0, 3.0, 2.7)


def test_zones_of_the_stairs():
    def at(x, y):
        return zone(FOOT, HEAD, 0.7, (x, y))
    assert at(1.0, 1.0) == at(1.1, 3.1) == at(1.0, -0.1) == STAIRS
    assert at(1.0, -0.5) == 0.0
    assert at(1.0, 3.5) == 2.7
    assert at(1.5, 1.0) is None
    assert at(1.0, 5.0) is None


def test_a_landing_corrects_the_height():
    track = HeightTrack()
    track.rest(0.0, 0.2, 0.0)                   # parked, the floor is at -0.2
    track.surface, track.height, time = -0.4, 1.0, 0.0      # really 1.2, after a missed step
    for _ in range(200):
        time += 0.02
        before = track.height
        track.update(time, 1.4, 0.0, below=0.0)
        assert abs(track.height - before) < 0.005           # without a jump
    assert track.height == pytest.approx(1.2, abs=0.01)


def test_the_first_step_is_not_the_floor():
    track = HeightTrack()
    track.rest(0.0, 0.2, 0.0)
    track.surface, track.height, time = 0.1, 1.2, 0.0
    for _ in range(10):                         # a step that seems to be at -0.1
        time += 0.02
        track.update(time, 1.3, 0.0, below=STAIRS)
    assert track.surface == pytest.approx(-0.1, abs=0.01)


def test_steps_below():
    foot, head = (0.0, 0.0, 0.0), (0.0, 3.25, 2.8)      # 14 steps of 0.25 m, 0.2 m high

    def below(y):
        return steps_below(foot, head, 14, (0.0, y))
    assert below(0.125) == pytest.approx([0.2])
    assert below(0.26) == pytest.approx([0.2, 0.4])
    assert below(0.36) == pytest.approx([0.2, 0.4])
    assert below(-0.13) == pytest.approx([0.0])
    assert below(3.3) == pytest.approx([2.6, 2.8])
    assert below(3.4) == pytest.approx([2.8])
    assert steps_below(foot, head, 0, (0.0, 1.0)) == []


def test_hovering_over_the_edge_of_a_step():
    """The beam flips between two steps, while PX4's speed is 5 cm/s off."""
    track = HeightTrack()
    track.rest(0.0, 0.2, 0.0)                   # the floor is at -0.2
    track.height, time = 1.6, 0.0
    for i in range(1000):
        time += DT
        level = (0.4, 0.6)[i // 2 % 2]          # above the floor, so the drone is at 1.6
        track.update(time, 1.8 - level, 0.05, STAIRS, [0.4, 0.6])
        assert track.height == pytest.approx(1.6, abs=0.02)


def test_the_step_next_to_the_expected_one():
    """The position is a bit off, so it hits a step that was not expected."""
    track = HeightTrack()
    track.rest(0.0, 0.2, 0.0)
    track.height, track.surface, time = 1.6, 0.6, 0.0
    random.seed(2)
    for _ in range(1000):
        time += DT
        track.update(time, 1.2 + random.gauss(0, 0.02), 0.0, STAIRS, [0.42])    # really 0.6
        assert track.height == pytest.approx(1.6, abs=0.04)


def test_readings_that_slide_from_one_step_to_the_next():
    """Slowly crossing an edge, the readings slide over in 0.2 s. The drone does not move."""
    track = HeightTrack()
    track.rest(0.0, 0.2, 0.0)
    track.height, track.surface = 1.6, 0.4              # above the floor, so it is at 1.6
    for i in range(1, 200):
        level = 0.4 + 0.2 * min(max((i - 50) / 10, 0.0), 1.0)
        track.update(i * DT, 1.8 - level, 0.0, STAIRS, [0.4, 0.6])
        assert track.height == pytest.approx(1.6, abs=0.04)
    assert track.surface == pytest.approx(0.4)          # 0.6 above the floor, which is at -0.2
