"""
Find where a lidar scan fits on the map. Only maths here, no ROS.

Every map square stores its distance to the nearest wall. Put the scan's points on the map:
if the position is right, they all land on walls and the distances are near zero. If not, the
distances and their slopes say which way to move the scan. Repeat until it stops moving.
(This is Gauss-Newton least squares on a distance field.)

On the stairs there is no map that fits. There the last few scans are used as a small map of their
own: RecentScans.
"""
from collections import deque
import math

import numpy as np
from scipy.ndimage import distance_transform_edt

WALL = 65               # map values above this are walls, out of 100
REACH = (0.6, 0.3, 0.15)  # m, ignore points further than this from a wall: loose, then strict
STEPS = 6               # position updates for each of those
MARGIN = 20             # squares added around the map, as walls often sit right on its edge
GOOD = 0.1              # m, a point this close to a wall counts as a match


class WallDistance:
    """The distance from any place on the map to the nearest wall."""

    def __init__(self, grid, resolution, origin_x, origin_y):
        """Take the map as rows of squares, with its corner at the origin."""
        walls = np.pad(np.asarray(grid) > WALL, MARGIN)
        self.usable = walls.any()
        self.field = distance_transform_edt(~walls) * resolution if self.usable else None
        self.resolution = resolution
        self.origin = np.array([origin_x, origin_y]) - MARGIN * resolution

    def look_up(self, points):
        """Return the distance and its slope in x and y. Off the map, the distance is inf."""
        # Measured from square centres, so each point sits between four of them.
        at = (points - self.origin) / self.resolution - 0.5
        rows, columns = self.field.shape
        inside = ((at >= 0) & (at < [columns - 1, rows - 1])).all(axis=1)
        distance, slope = np.full(len(points), np.inf), np.zeros((len(points), 2))
        corner = at[inside].astype(int)
        (c, r), (u, v) = corner.T, (at[inside] - corner).T
        a, b = self.field[r, c], self.field[r, c + 1]
        d, e = self.field[r + 1, c], self.field[r + 1, c + 1]
        distance[inside] = (a * (1 - u) + b * u) * (1 - v) + (d * (1 - u) + e * u) * v
        slope[inside, 0] = ((b - a) * (1 - v) + (e - d) * v) / self.resolution
        slope[inside, 1] = ((d - a) * (1 - u) + (e - b) * u) / self.resolution
        return distance, slope


class RecentScans:
    """A small map made of the last few scans, put where the drone was when it took them."""

    def __init__(self, count=6, resolution=0.05):
        self.scans = deque(maxlen=count)
        self.resolution = resolution
        self.walls = None           # worked out when needed

    def add(self, points):
        """Add a scan, as points on the map."""
        self.scans.append(points)
        self.walls = None

    def restart(self, points):
        """Forget the older scans, because everything looks different from here."""
        self.scans.clear()
        self.add(points)

    def map(self):
        """Return the WallDistance of these scans, or None if there are none."""
        if self.walls is None and sum(map(len, self.scans)):
            points = np.concatenate(self.scans)
            corner = points.min(axis=0)
            c, r = ((points - corner) / self.resolution).astype(int).T
            grid = np.zeros((r.max() + 1, c.max() + 1), np.int8)
            grid[r, c] = 100
            self.walls = WallDistance(grid, self.resolution, *corner)
        return self.walls


def place(points, pose):
    """Move points from the drone's own view to the map."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return points @ np.array([[c, s], [-s, c]]) + pose[:2]


def match(points, walls, guess):
    """
    Improve a guessed pose (x, y, yaw) by fitting scan points onto the walls.

    Returns the new pose and its score: the share of points that landed on a wall.
    The pose is None if the walls in view cannot fix it, as in a long plain corridor.
    """
    pose = np.array(guess, float)
    for reach in REACH:
        for _ in range(STEPS):
            on_map = place(points, pose)
            distance, slope = walls.look_up(on_map)
            near = distance < reach
            if near.sum() < 30:
                return None, 0.0
            arm = on_map[near] - pose[:2]
            # How each point's distance changes as the drone moves in x, y and yaw.
            change = np.column_stack(
                [slope[near], slope[near, 1] * arm[:, 0] - slope[near, 0] * arm[:, 1]])
            normal = change.T @ change
            if np.linalg.eigvalsh(normal[:2, :2])[0] < 0.05 * near.sum():
                return None, 0.0        # free to slide along the walls
            step = np.linalg.solve(normal, -change.T @ distance[near])
            pose += step
            if np.abs(step).max() < 1e-4:
                break
    distance, _ = walls.look_up(place(points, pose))
    return pose, float((distance < GOOD).mean())
