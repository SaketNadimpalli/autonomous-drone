"""
A 3D map made of small cubes, called voxels. Only maths here, no ROS.

Each voxel has a score: above 0 is solid, below 0 is free, and 0 is not known. Every depth
image votes:

    a pixel's 3D point falls inside the voxel      +HIT, something is there
    the camera sees past the voxel                 -1, nothing is there
    the voxel is hidden, or outside the picture    no vote

So one bad reading is soon outvoted, and a chair that is moved away disappears.

Positions are in metres in the map's frame. The camera's own axes are x right, y down and
z forward, and "depth" is the distance along z.
"""
import numpy as np

HIT = 3             # a hit counts for more than a miss: overlooking a wall is worse
MOST = 15           # scores stop here, so that the map can still change its mind
LEAST = -5
GROW = 2.0          # m of extra space whenever the grid has to grow


def turned(points, turn):
    """
    Turn rows of x, y, z by a 3 x 3 matrix.

    The same as points @ turn.T. But numpy spreads that over every processor core and keeps them
    all busy, even for a job this small.
    """
    return np.einsum('ij,kj->ki', turn, points)


class VoxelGrid:

    def __init__(self, size=0.05, nearest=0.25, farthest=4.0):
        self.size = size                # m, the side of a voxel
        self.nearest = nearest          # m of depth, closer readings are not used
        self.farthest = farthest        # m of depth, further ones only show free space
        self.first = None               # index of the corner voxel: position / size
        self.score = np.zeros((0, 0, 0), np.int8)

    def update(self, depth, lens, turn, place):
        """
        Add one depth image.

        depth is an array of metres, inf where nothing is in reach and nan where unknown.
        lens is (fx, fy, cx, cy) in pixels. turn (3 x 3) and place are the camera's in the map.
        """
        turn, place = np.asarray(turn, np.float32), np.asarray(place, np.float32)
        low, high = self.box_in_view(depth.shape, lens, turn, place)
        self.make_room(low, high)
        corner = low - self.first
        part = self.score[tuple(slice(a, b) for a, b in zip(corner, corner + high - low))]

        hit = np.zeros(part.shape, bool)
        points = turned(self.points(depth, lens), turn) + place
        hit[tuple((np.floor(points / self.size).astype(int) - low).T)] = True
        free = self.seen_past(depth, lens, turn, place, low, high) & ~hit

        part[hit] = np.minimum(part[hit] + HIT, MOST)
        part[free] = np.maximum(part[free] - 1, LEAST)

    def points(self, depth, lens):
        """Turn each usable pixel into a 3D point in the camera's axes."""
        fx, fy, cx, cy = lens
        v, u = np.nonzero((depth > self.nearest) & (depth < self.farthest))
        z = depth[v, u]
        return np.stack([(u + 0.5 - cx) / fx * z, (v + 0.5 - cy) / fy * z, z], axis=1)

    def box_in_view(self, shape, lens, turn, place):
        """Return the first and last + 1 voxel of a box around everything the camera can see."""
        fx, fy, cx, cy = lens
        far = self.farthest
        ends = [((u - cx) / fx * far, (v - cy) / fy * far, far)
                for u in (0, shape[1]) for v in (0, shape[0])]
        ends = turned(np.array([(0, 0, 0)] + ends), turn) + place
        # One voxel extra on each side, for rounding.
        return (np.floor(ends.min(axis=0) / self.size).astype(int) - 1,
                np.floor(ends.max(axis=0) / self.size).astype(int) + 2)

    def seen_past(self, depth, lens, turn, place, low, high):
        """Return which voxels in a box have the camera seeing something further away."""
        # Middles of the voxels along each side of the box, seen from the camera. Adding the
        # three sides gives every voxel, which is much faster than turning each one.
        x, y, z = ((np.arange(a, b, dtype=np.float32) + 0.5) * self.size - p
                   for a, b, p in zip(low, high, place))

        def along(axis):
            a, b, c = turn[:, axis]
            return (a * x[:, None, None] + b * y[:, None] + c * z).ravel()

        forward = along(2)
        near = np.flatnonzero((forward > self.nearest) & (forward < self.farthest))
        forward = forward[near]
        fx, fy, cx, cy = lens
        u = np.floor(along(0)[near] / forward * fx + cx).astype(int)
        v = np.floor(along(1)[near] / forward * fy + cy).astype(int)
        inside = (u >= 0) & (u < depth.shape[1]) & (v >= 0) & (v < depth.shape[0])
        near = near[inside]
        # A whole voxel of doubt, so that a surface does not remove itself.
        past = forward[inside] + self.size < depth[v[inside], u[inside]]
        free = np.zeros(high - low, bool)
        free.ravel()[near[past]] = True
        return free

    def make_room(self, low, high):
        """Grow the grid if this box does not fit. What is already there is kept."""
        if self.first is None:
            self.first = low.copy()
        last = self.first + self.score.shape
        extra = int(GROW / self.size)
        before = np.where(low < self.first, self.first - low + extra, 0)
        after = np.where(high > last, high - last + extra, 0)
        if before.any() or after.any():
            self.score = np.pad(self.score, list(zip(before, after)))
            self.first = self.first - before

    def solid(self):
        """Return the middles of all solid voxels, as rows of x, y, z."""
        if self.first is None:
            return np.zeros((0, 3), np.float32)
        return ((np.argwhere(self.score > 0) + self.first + 0.5) * self.size).astype(np.float32)

    def look_up(self, points):
        """Return the scores at some positions. Anywhere outside the grid is 0, not known."""
        points = np.asarray(points, float).reshape(-1, 3)
        if self.first is None:
            return np.zeros(len(points), np.int8)
        cells = np.floor(points / self.size).astype(int) - self.first
        inside = ((cells >= 0) & (cells < self.score.shape)).all(axis=1)
        scores = np.zeros(len(points), np.int8)
        scores[inside] = self.score[tuple(cells[inside].T)]
        return scores
