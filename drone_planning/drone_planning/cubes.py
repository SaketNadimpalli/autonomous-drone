"""Read the 3D map from a drone_msgs/VoxelGrid message."""
import numpy as np

from drone_planning import grid
from drone_planning.safety import columns_level_with


class Cubes:
    """The 3D map from a VoxelGrid message, looked at from above."""

    def __init__(self, msg):
        self.corner, self.size = msg.corner, msg.size
        count = int(np.prod(msg.shape))
        self.solid, self.free = (
            np.unpackbits(np.frombuffer(bits, np.uint8), count=count)
            .reshape(msg.shape).astype(bool) for bits in (msg.solid, msg.free))

    def level_with(self, info, height, below, above):
        """
        Return the map's squares with something solid level with the drone.

        And say for each square of the map if any cube there has not been seen.
        """
        solid, unseen = columns_level_with(
            self.solid, self.free, self.corner.z, self.size, height, below, above)
        places = (np.argwhere(solid) + 0.5) * self.size + (self.corner.x, self.corner.y)

        # Look up the cube at the middle of each square. Outside the 3D map is not seen.
        origin = info.origin.position
        x = origin.x + (np.arange(info.width) + 0.5) * info.resolution
        y = origin.y + (np.arange(info.height) + 0.5) * info.resolution
        i = np.floor((x - self.corner.x) / self.size).astype(int)
        j = np.floor((y - self.corner.y) / self.size).astype(int)
        across = np.flatnonzero((i >= 0) & (i < unseen.shape[0]))
        up = np.flatnonzero((j >= 0) & (j < unseen.shape[1]))
        on_map = np.ones((info.height, info.width), bool)
        on_map[np.ix_(up, across)] = unseen[np.ix_(i[across], j[up])].T
        return grid.squares(info, places), on_map
