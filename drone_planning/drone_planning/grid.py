"""
Read map and point messages, and change between metres and squares.

A square is (row, column) on a flat map, and (layer, row, column) on a stack of them.
"""
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField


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


def squares(info, places):
    """Return the (row, column) of many places at once. They may be off the map."""
    corner = info.origin.position
    return np.floor((np.asarray(places)[:, ::-1] - (corner.y, corner.x))
                    / info.resolution).astype(int)


def middle(info, square):
    """Return the middle of a square in metres."""
    return (info.origin.position.x + (square[1] + 0.5) * info.resolution,
            info.origin.position.y + (square[0] + 0.5) * info.resolution)


class Layers:
    """A stack of safety maps, one for each flying height, from a SafetyLayers message."""

    def __init__(self, msg):
        self.info = msg.info
        self.lowest, self.spacing = msg.lowest, msg.spacing
        self.cost = np.array(msg.data, np.int8).reshape(
            msg.layers, msg.info.height, msg.info.width)
        # How many squares high one layer is.
        self.rise = msg.spacing / msg.info.resolution

    def exact_square(self, place):
        """Return where an (x, y, z) place is. Whole numbers are the middles of squares."""
        return ((place[2] - self.lowest) / self.spacing, *exact_square(self.info, place))

    def square(self, place):
        """Return the (layer, row, column) a place is in, or None if it is outside."""
        found = tuple(round(v) for v in self.exact_square(place))
        inside = all(0 <= v < n for v, n in zip(found, self.cost.shape))
        return found if inside else None

    def middle(self, square):
        """Return the middle of a square in metres."""
        return (*middle(self.info, square[1:]), self.lowest + square[0] * self.spacing)


def cloud_points(msg):
    """Return the points of a cloud made of only x, y and z, as rows."""
    return np.frombuffer(msg.data, np.float32).reshape(-1, 3)


def points_cloud(header, points):
    """Return a message for points in rows of x, y and z."""
    points = np.asarray(points, np.float32).reshape(-1, 3)
    return PointCloud2(
        header=header, height=1, width=len(points), point_step=12, row_step=12 * len(points),
        fields=[PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                for i, n in enumerate('xyz')],
        is_dense=True, data=points.tobytes())
