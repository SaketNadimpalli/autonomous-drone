"""Change between places in metres and (row, column) squares of an OccupancyGrid message."""
import numpy as np


def values(msg):
    """Return the map as a 2D array, indexed by row and column."""
    return np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width)


def exact_square(info, place):
    """Return where a place is, in squares. Whole numbers are the middles of squares."""
    return ((place[1] - info.origin.position.y) / info.resolution - 0.5,
            (place[0] - info.origin.position.x) / info.resolution - 0.5)


def square(info, place):
    """Return the (row, column) a place is in, or None if it is off the map."""
    r, c = (round(v) for v in exact_square(info, place))
    return (r, c) if 0 <= r < info.height and 0 <= c < info.width else None


def middle(info, square):
    """Return the middle of a square in metres."""
    return (info.origin.position.x + (square[1] + 0.5) * info.resolution,
            info.origin.position.y + (square[0] + 0.5) * info.resolution)
