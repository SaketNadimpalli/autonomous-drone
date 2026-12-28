"""Read map and point messages, and change between metres and (row, column) squares."""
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
