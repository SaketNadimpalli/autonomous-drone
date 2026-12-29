"""Check that gaps in the 3D map are found, and that the drone picks a view that shows them."""
import math

from drone_exploration.gaps import best_view, Camera, find_gaps, group
import numpy as np

SIZE = 0.05
CORNER = np.zeros(3)
CAMERA = Camera(math.radians(33), math.radians(26), 0.45, 3.5)


def room():
    """Return a free room of 5 x 4 x 2 m, with a shell of solid cubes around it."""
    solid = np.ones((100, 80, 40), bool)
    solid[1:-1, 1:-1, 1:-1] = False
    return solid, ~solid


def gaps_of(solid, free, smallest=5):
    return find_gaps(solid, free, np.ones(solid.shape, bool), smallest)


def look(free, gaps, spots, costs=None, near=1.0, fewest=1):
    members, counts, _ = group(gaps, 4)
    costs = np.ones(len(spots)) if costs is None else np.array(costs)
    return best_view(free, CORNER, SIZE, (members + 0.5) * SIZE, counts,
                     np.array(spots, float), costs, CAMERA, near, fewest)


def test_finished_room_has_no_gaps():
    solid, free = room()
    assert len(gaps_of(solid, free)) == 0


def test_only_the_outside_of_an_unseen_box_counts():
    solid, free = room()
    free[40:50, 40:50, 10:20] = False
    assert len(gaps_of(solid, free)) == 10**3 - 8**3
    solid[39:51, 39:51, 9:21] = True
    free &= ~solid
    # Now it is a box with a solid skin, so what is inside does not matter.
    solid[40:50, 40:50, 10:20] = False
    assert len(gaps_of(solid, free)) == 0


def test_specks_are_left_out():
    solid, free = room()
    free[40, 40, 20] = False
    assert len(gaps_of(solid, free)) == 0
    assert len(gaps_of(solid, free, smallest=1)) == 1


def test_faces_the_gap():
    solid, free = room()
    free[90:95, 38:42, 18:22] = False
    view = look(free, gaps_of(solid, free), [(2.5, 2.0, 1.0)])
    assert abs(view.heading) < 0.3
    free[:] = ~solid
    free[5:10, 38:42, 18:22] = False
    view = look(free, gaps_of(solid, free), [(2.5, 2.0, 1.0)])
    assert abs(view.heading - math.pi) < 0.3


def test_does_not_look_through_a_wall():
    solid, free = room()
    free[90:95, 38:42, 18:22] = False
    solid[70] = True
    free[70] = False
    gaps = gaps_of(solid, free)
    assert look(free, gaps, [(2.5, 2.0, 1.0)]) is None
    # Nor through space that has not been seen.
    solid[70, 1:-1, 1:-1] = False
    only = gaps[gaps[:, 0] >= 90]
    assert look(free, only, [(2.5, 2.0, 1.0)]) is None


def test_goes_down_to_look_under_a_table():
    solid, free = room()
    solid[60:90, 20:60, 14] = True          # a table top, 0.7 m high
    free[60:90, 20:60, 14] = False
    free[62:88, 22:58, 2:12] = False        # nobody has looked under it
    gaps = gaps_of(solid, free)
    view = look(free, gaps, [(1.0, 2.0, 1.7), (1.0, 2.0, 0.8)])
    assert view.place[2] == 0.8


def test_prefers_the_cheaper_view():
    solid, free = room()
    free[45:50, 38:42, 18:22] = False
    spots = [(0.5, 2.0, 1.0), (4.4, 2.0, 1.0)]
    gaps = gaps_of(solid, free)
    assert look(free, gaps, spots, [1.0, 6.0]).place[0] == 0.5
    assert look(free, gaps, spots, [6.0, 1.0]).place[0] == 4.4


def test_quick_guess_does_not_change_the_answer():
    rng = np.random.default_rng(1)
    solid, free = room()
    for _ in range(12):
        x, y, z = rng.integers(5, (85, 65, 25))
        free[x:x + 10, y:y + 10, z:z + 10] = False
    gaps = gaps_of(solid, free)
    spots = rng.uniform((0.5, 0.5, 0.8), (4.5, 3.5, 1.7), (40, 3))
    costs = rng.uniform(0, 8, 40)
    best = look(free, gaps, spots, costs)
    each = [look(free, gaps, [s], [c]) for s, c in zip(spots, costs)]
    scores = [v.gaps / (v.cost + 1.0) for v in each if v]
    assert abs(best.gaps / (best.cost + 1.0) - max(scores)) < 1e-9
