"""
Find the steps of a staircase in the 3D map. Only maths here, no ROS.

You put a ramp roughly over the stairs, and this finds where they really are:

1. The front of a step is a short upright face: a stack of a few solid cubes. A wall is a much
   taller stack, and a floor or the top of a step a lower one.
2. The fronts of one staircase are evenly spaced, both along and up. So take two neighbours, work
   out where all the others should be, and count how many are there. Keep the best pair.
3. All fronts are parallel. How they lean compared with the ramp gives the true direction.
4. The spacing gives the first and the last front, even if the last ones have not been seen, and
   the ends of the fronts give the sides.

Places are in metres. "along" is how far up the stairs, and "aside" how far to the left.
"""
from collections import namedtuple
import math

import numpy as np

FRONT = 0.08, 0.32      # m, how tall a stack of cubes may be to count as the front of a step
DEEP = 0.18, 0.42       # m from one front to the next
HIGH = 0.12, 0.24       # m from one step to the next
CLOSE = 0.045           # m along, a front may be this far from where it should be
CLOSE_UP = 0.07         # m up. More, because the cubes make the heights less exact
LEAST = 5               # fronts that must be found
SHARE = 0.4             # of all the fronts, at least this many must be found
REACH_ALONG = 1.3       # m that the ramp may be off along the stairs
REACH_ASIDE = 0.6       # m that it may be off to the side
REACH_UP = 1.0          # m above and below the ramp to look
MOST_TURN = 0.35        # rad that it may be turned
UNSURE = 0.35           # of a step. If the last one ends this far from the floor, it is not sure
RISE_KEPT = 0.12        # m, below this the steps agree with the ramp, whose height is then kept

Steps = namedtuple('Steps', 'foot head width count seen')


def stacks(points, size):
    """Return the x, y, bottom and top of each stack of solid cubes, one row for each."""
    if not len(points):
        return np.zeros((0, 4))
    cells = np.round((points - points[0]) / size).astype(int)
    cells = cells[np.lexsort((cells[:, 2], cells[:, 1], cells[:, 0]))]
    step = np.diff(cells, axis=0)
    new = np.r_[True, (step[:, 0] != 0) | (step[:, 1] != 0) | (step[:, 2] > 1)]
    first = np.flatnonzero(new)
    last = np.r_[first[1:], len(cells)] - 1
    x, y, bottom = (cells[first] * size + points[0]).T
    return np.c_[x, y, bottom - size / 2, cells[last, 2] * size + points[0][2] + size / 2]


def spacing(along, up):
    """
    Find the evenly spaced fronts: return (along of one, deep, height of its top, high) or None.

    along and up are those of the top of each stack.
    """
    # Stacks of one front lie together. Those groups are what the pairs are taken from.
    order = np.argsort(along)
    groups = np.split(order, np.flatnonzero(np.diff(along[order]) > 0.03) + 1)
    fronts = np.array([(np.median(along[g]), np.median(up[g]), len(g)) for g in groups])
    best, found = 0, None
    for a, low, _ in fronts:
        for b, high, _ in fronts:
            if not (DEEP[0] < b - a < DEEP[1] and HIGH[0] < high - low < HIGH[1]):
                continue
            guess = a, b - a, low, high - low
            for _ in range(3):          # each time with more of the fronts, so more exact
                n = np.round((along - guess[0]) / guess[1])
                fits = ((np.abs(along - guess[0] - n * guess[1]) < CLOSE)
                        & (np.abs(up - guess[2] - n * guess[3]) < CLOSE_UP))
                if len(np.unique(n[fits])) < 3:
                    break
                deep, first = np.polyfit(n[fits], along[fits], 1)
                rise, level = np.polyfit(n[fits], up[fits], 1)
                guess = first, deep, level, rise
            else:
                score = len(np.unique(n[fits])) + fits.mean()
                if score > best:
                    best, found = score, guess
    return found


def find_steps(points, size, foot, head, width, feet):
    """
    Return the Steps nearest to a ramp, or a str that says why there are none.

    points are the middles of the solid cubes of the map, and size is their side. foot, head and
    width are those of the ramp. The heights of foot and head are those of base_link of a drone
    standing there, feet above the real floor.
    """
    foot, head = np.array(foot, float), np.array(head, float)
    turn = math.atan2(head[1] - foot[1], head[0] - foot[0])
    length, rise = math.dist(foot[:2], head[:2]), head[2] - foot[2]
    level = foot[2] - feet
    away = points[:, :2] - foot[:2]
    near = np.hypot(*away.T) < length + REACH_ALONG
    everything = stacks(points[near], size)
    tall = everything[:, 3] - everything[:, 2]
    fronts = everything[(tall > FRONT[0]) & (tall < FRONT[1])]
    # Use the tops: seen from below, each step hides the lower part of the next one.
    up = fronts[:, 3] - size / 2

    def place(rows, turn):
        x, y = (rows[:, :2] - foot[:2]).T
        return (x * math.cos(turn) + y * math.sin(turn), y * math.cos(turn) - x * math.sin(turn))

    def on_ramp(turn):
        along, aside = place(fronts, turn)
        slope = level + np.clip(along / length, 0, 1) * rise
        return ((np.abs(aside) < width / 2 + REACH_ASIDE) & (along > -REACH_ALONG)
                & (along < length + REACH_ALONG) & (np.abs(up - slope) < REACH_UP))

    use = on_ramp(turn)
    fronts, up = fronts[use], up[use]
    if len(fronts) < LEAST:
        return 'no steps seen there yet.'
    start, guess = turn, None
    # The ramp may be turned so far that the fronts smear out. So try some directions first.
    for trial in np.linspace(-MOST_TURN, MOST_TURN, 15):
        along, _ = place(fronts, start + trial)
        found = spacing(along, up)
        if found is None:
            continue
        n, fits = which(along, up, found)
        score = fits.sum()
        if guess is None or score > guess[0]:
            guess = score, start + trial, found
    if guess is None:
        return 'no evenly spaced steps seen there yet.'
    _, turn, found = guess
    for _ in range(6):
        along, aside = place(fronts, turn)
        n, fits = which(along, up, found)
        # How the fronts lean: the along of each front, against aside.
        a, s = along[fits].copy(), aside[fits].copy()
        for k in np.unique(n[fits]):
            one = n[fits] == k
            a[one] -= a[one].mean()
            s[one] -= s[one].mean()
        turn -= math.atan2((a * s).sum(), (s * s).sum())
        along, _ = place(fronts, turn)
        found = spacing(along, up) or found
    along, aside = place(fronts, turn)
    n, fits = which(along, up, found)
    first, deep, top, high = found
    if abs(math.remainder(turn - start, 2 * math.pi)) > MOST_TURN:
        return 'the steps there go another way than the ramp.'

    # Number the fronts from the floor, and count how many it takes to the next floor.
    # The heights alone could be one step off, which is 0.25 m along. So look at the map too: the
    # floor should be before the first front, and the top of the first step behind it.
    lowest = round((level + high - top) / high)
    low = points[near][points[near][:, 2] < level + 3 * high]
    x, y = place(low, turn)
    low = np.c_[x, low[:, 2]][np.abs(y - np.median(aside[fits])) < width / 3]
    misses = {}
    for k in (lowest - 1, lowest, lowest + 1):
        start = first + k * deep
        before = low[(low[:, 0] > start - 0.3) & (low[:, 0] < start - 0.05), 1]
        behind = low[(low[:, 0] > start + 0.05) & (low[:, 0] < start + deep - 0.05), 1]
        if min(len(before), len(behind)) >= 5:
            misses[k] = max(abs(np.median(before) - level), abs(np.median(behind) - level - high))
    lowest = min(misses, key=misses.get, default=None)
    if lowest is None or misses[lowest] > high / 2:
        return 'the lowest step is not seen yet.'
    first, n = first + lowest * deep, n - lowest
    count = round(rise / high)
    if abs(rise / high - count) > UNSURE:
        return f'it could be {math.floor(rise / high)} or {math.ceil(rise / high)} steps.'
    fits &= (n >= 0) & (n < count)
    seen = len(np.unique(n[fits]))
    if seen < max(LEAST, SHARE * count):
        return f'only {seen} of about {count} steps seen yet.'
    if abs(count * high - rise) > RISE_KEPT:
        rise = count * high

    # If the stairs go almost along the cubes, the fronts look straight while they are not. The
    # sides show a turn better, as they are as long as the whole staircase.
    spots, right, left = sides(along, aside, n, fits)
    if len(spots) < LEAST:
        return 'the sides of the steps are not seen yet.'
    lean = math.atan(middle_slope(spots, (left + right) / 2))
    turn += lean
    first *= math.cos(lean)     # it is measured from the foot of the ramp, so it hardly changes
    along, aside = place(fronts, turn)
    _, right, left = sides(along, aside, n, fits)
    right, left = np.median(right) - size / 2, np.median(left) + size / 2
    middle = (left + right) / 2

    def spot(along, z):
        return (foot[0] + along * math.cos(turn) - middle * math.sin(turn),
                foot[1] + along * math.sin(turn) + middle * math.cos(turn), z)
    return Steps(spot(first, foot[2]), spot(first + (count - 1) * deep, foot[2] + rise),
                 left - right, count, seen)


def sides(along, aside, n, fits):
    """Return for each front that is well seen: its along, and its right and left end."""
    rows = [(along[one].mean(), *np.percentile(aside[one], (1, 99)))
            for one in (fits & (n == k) for k in np.unique(n[fits])) if one.sum() > 5]
    return np.array(rows).reshape(-1, 3).T


def middle_slope(x, y):
    """Return the slope of a line through points. A few wrong points do not matter."""
    a, b = np.triu_indices(len(x), 1)
    return np.median((y[b] - y[a]) / (x[b] - x[a]))


def which(along, up, found):
    """Return which front each stack belongs to, and whether it really fits there."""
    first, deep, top, high = found
    n = np.round((along - first) / deep).astype(int)
    return n, ((np.abs(along - first - n * deep) < CLOSE)
               & (np.abs(up - top - n * high) < CLOSE_UP))
