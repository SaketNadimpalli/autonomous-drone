"""
Decide which floor the drone is on, from its height. Only maths here, no ROS.

A floor counts while the drone is between BOTTOM and TOP above it. Everything else is "between":
on the stairs the lidar sees steps, the edge of the floor above, or bits of both floors, so the map
of neither fits.

Heights are in metres above the first floor, measured like the drone's own: 0 is parked.
"""
BOTTOM = 0.7        # m, the lidar is not used below this
TOP = 2.1           # m, just above the highest the drone flies. The ceiling is not far away
ROOM = 0.1          # m further in before it counts as on a floor, so it does not flicker
SAME = 0.5          # m, levels closer than this are the same floor


def levels_of(heads):
    """Return the level of every floor, given the levels that the stairs lead up to."""
    levels = [0.0]
    for level in sorted(heads):
        if level - levels[-1] > SAME:
            levels.append(level)
    return levels


def is_on(height, levels, i, room=0.0):
    """Return True if this height belongs to floor i, counted from 0."""
    above = height - levels[i]
    # The first floor has no bottom: the drone takes off from it.
    return (i == 0 or above >= BOTTOM + room) and above <= TOP - room


def choose_floor(height, levels, number, between):
    """Return the floor's number, from 1, and whether the drone is between floors."""
    if len(levels) == 1:
        return 1, False
    if not between and number <= len(levels) and is_on(height, levels, number - 1):
        return number, False
    for i in range(len(levels)):
        if is_on(height, levels, i, ROOM):
            return i + 1, False
    return min(number, len(levels)), True
