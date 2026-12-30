"""
Read map and point messages, and change between metres and squares.

A square is (row, column) on a flat map, and (layer, row, column) on a stack of them.
"""
import numpy as np
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import PointCloud2, PointField

GLASS_MARGIN = 0.2      # m that marked glass may be off, in any direction
SAME_FLOOR = 0.5        # m in height, things closer than this are on the same floor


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


def wall_squares(info, start, end, extra=0.0):
    """
    Return the squares of a straight wall between two (x, y) places, in rows of (row, column).

    It is made extra metres longer at both ends. Squares off the map are left out.
    """
    start, end = np.asarray(start, float), np.asarray(end, float)
    length = np.linalg.norm(end - start)
    if length > 0:
        longer = (end - start) / length * extra
        start, end = start - longer, end + longer
    steps = int(4 * np.linalg.norm(end - start) / info.resolution) + 2      # four per square
    found = np.unique(squares(info, np.linspace(start, end, steps)), axis=0)
    return found[((found >= 0) & (found < (info.height, info.width))).all(axis=1)]


def add_glass(values, info, glass, level=0.0):
    """
    Mark a drone_msgs/Glass message as walls on the map of one floor. None means no glass.

    level is how high that floor is. Panes on other floors are left out.

    The wall is thicker and longer than the pane, because a pane can be some way off: it is placed
    by hand, and a saved one moves along with where the map started.
    """
    if glass is None or not glass.starts:
        return
    clear = np.ones(values.shape, bool)
    for a, b in zip(glass.starts, glass.ends):
        if abs(a.z - level) > SAME_FLOOR:
            continue
        found = wall_squares(info, (a.x, a.y), (b.x, b.y), extra=GLASS_MARGIN)
        clear[tuple(found.T)] = False
    if not clear.all():
        values[distance_transform_edt(clear) * info.resolution <= GLASS_MARGIN] = 100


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
