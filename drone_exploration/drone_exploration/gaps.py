"""
Choose where to look next to complete the 3D map. Only maths here, no ROS.

A gap is a cube the camera has not seen, right next to one it knows is free. It is the 3D version
of an edge in edges.py: the end of what the camera knows. The unseen inside of a wall is not a
gap, because only solid cubes touch it.

A view is a place, a height and a heading. The best view shows many gaps for little flying:

    number of gaps the camera would see / (cost of the route there + near)

A gap can be seen if it is inside the camera's picture, and every cube on the straight line to it
is known to be free.

There are thousands of gaps, so they are first put together in blocks. Each block counts as many
as it holds, but only one of its gaps is tested.
"""
from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage

HEADINGS = np.arange(24) * 2 * math.pi / 24
STEP = 0.05         # m between the points checked on a line of sight
END = 0.1           # m before the gap where the check stops: the gap itself is not free


@dataclass
class Camera:
    half_width: float   # rad it sees to each side
    half_height: float  # rad it sees up and down
    nearest: float      # m, anything closer is not looked at
    farthest: float     # m


@dataclass
class View:
    place: tuple        # x, y, z in metres
    heading: float
    blocks: np.ndarray  # which blocks it shows
    gaps: int           # how many gaps those hold
    cost: float         # of the route there, in metres


def find_gaps(solid, free, inside, smallest):
    """
    Return the (x, y, z) numbers of the cubes that are gaps.

    inside marks the cubes that matter, such as those over floor that has been seen. Patches with
    fewer cubes than smallest are left out.
    """
    beside_free = np.zeros(free.shape, bool)
    for axis in range(3):
        a, b = np.moveaxis(beside_free, axis, 0), np.moveaxis(free, axis, 0)
        a[1:] |= b[:-1]
        a[:-1] |= b[1:]
    gaps = beside_free & ~free & ~solid & inside
    patches, _ = ndimage.label(gaps, np.ones((3, 3, 3), bool))
    size = np.bincount(patches.ravel())
    return np.argwhere(gaps & (size[patches] >= smallest))


def group(gaps, side):
    """
    Put gaps into blocks of side x side x side cubes.

    Return one gap from each block, how many gaps the block holds, and for each gap its block.
    """
    if not len(gaps):
        return gaps, np.zeros(0, int), np.zeros(0, int)
    _, first, block, count = np.unique(
        gaps // side, axis=0, return_index=True, return_inverse=True, return_counts=True)
    return gaps[first], count, block.ravel()


def in_picture(place, points, camera):
    """Return for each heading (rows) and point (columns) if the point is in the picture."""
    away = points - place
    flat = np.hypot(away[:, 0], away[:, 1])
    turn = np.arctan2(away[:, 1], away[:, 0]) - HEADINGS[:, None]
    turn = np.abs((turn + math.pi) % (2 * math.pi) - math.pi)
    ahead = flat * np.cos(turn)
    return ((turn < camera.half_width) & (flat > camera.nearest) & (flat < camera.farthest)
            & (np.abs(away[:, 2]) < ahead * math.tan(camera.half_height)))


def in_reach(place, points, camera):
    """Return which points the camera could see from a place if it faced the right way."""
    away = points - place
    flat = np.hypot(away[:, 0], away[:, 1])
    return np.flatnonzero((flat > camera.nearest) & (flat < camera.farthest)
                          & (np.abs(away[:, 2]) < flat * math.tan(camera.half_height)))


def guess_most(place, points, counts, camera):
    """
    Return the most gaps any heading could show from a place. Never too low, and quick.

    It counts the gaps in each direction, and adds up the directions that fit in the picture. It
    does not look at what is in the way.
    """
    near = in_reach(place, points, camera)
    away = points[near] - place
    part = 2 * math.pi / len(HEADINGS)
    direction = np.rint(np.arctan2(away[:, 1], away[:, 0]) / part).astype(int)
    each = np.bincount(direction % len(HEADINGS), counts[near], len(HEADINGS))
    reach = round(camera.half_width / part)
    return sum(np.roll(each, i) for i in range(-reach, reach + 1)).max()


def clear_lines(free, corner, size, place, points, skip):
    """
    Return which points have only free cubes on the line from a place.

    The first part of the line, skip metres, is not checked: the drone itself fits there.
    """
    away = points - place
    length = np.linalg.norm(away, axis=1)
    clear = np.ones(len(points), bool)
    # Go out from the drone step by step, and drop a line as soon as something is on it.
    for along in np.arange(skip, length.max(initial=0.0), STEP):
        left = np.flatnonzero(clear & (along <= length - END))
        spots = place + away[left] * (along / length[left, None])
        x, y, z = np.floor((spots - corner) / size).astype(int).T
        inside = ((x >= 0) & (y >= 0) & (z >= 0)
                  & (x < free.shape[0]) & (y < free.shape[1]) & (z < free.shape[2]))
        clear[left[~inside]] = False
        clear[left[inside]] = free[x[inside], y[inside], z[inside]]
    return clear


def middle_heading(seen, counts, points, place):
    """Return the row of seen with the most gaps. Of equally good ones, the most central."""
    totals = seen @ counts
    good = np.flatnonzero(totals >= 0.98 * totals.max())
    shown = seen[good[0]] * counts
    away = shown @ (points - place)
    turn = HEADINGS[good] - math.atan2(away[1], away[0])
    return int(good[np.cos(turn).argmax()])


def best_view(free, corner, size, points, counts, spots, costs, camera, near, fewest):
    """
    Return the view with the most gaps for its cost, or None if all show fewer than fewest.

    points are gaps in metres and counts how many each stands for. spots are places the drone can
    fly to and costs what that takes, in metres.

    Checking lines of sight is slow. So first every view is scored as if nothing were in the way.
    That can only be too high, so once the score of the best checked view is higher than the next
    guess, the rest cannot beat it.
    """
    if not len(points) or not len(spots):
        return None
    guesses = np.array([guess_most(spot, points, counts, camera) for spot in spots])
    guesses = np.where(guesses >= fewest, guesses / (costs + near), 0.0)
    best, best_score = None, 0.0
    for i in np.argsort(-guesses, kind='stable'):
        if guesses[i] <= best_score:
            break
        near_by = in_reach(spots[i], points, camera)
        near_by = near_by[clear_lines(free, corner, size, spots[i], points[near_by],
                                      camera.nearest)]
        if not len(near_by):
            continue
        seen = in_picture(spots[i], points[near_by], camera)
        totals = seen @ counts[near_by]
        heading = middle_heading(seen, counts[near_by], points[near_by], spots[i])
        score = totals[heading] / (costs[i] + near)
        if totals[heading] >= fewest and score > best_score:
            best_score = score
            best = View(tuple(float(v) for v in spots[i]), float(HEADINGS[heading]),
                        near_by[seen[heading]], int(totals[heading]), float(costs[i]))
    return best
