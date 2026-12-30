"""
The lane the drone flies along marked stairs. Only maths here, no ROS.

It goes over the middle of the stairs, at the usual height above them, and straight on for a bit
past both ends:

                         ______
                        /     floor above
        ______________ /
       lane         / /___
                   __/ stairs
        __________/
          floor

Stairs are hardly wider than the drone, and often have glass beside them. So the lane is only a few
squares wide, and inside it the person who marked the stairs is trusted, not the safety map. The
drone still stops for anything the lidar or the camera sees in its way.

The sides of the stairs count as walls on both floors. Upstairs, so does the edge above the first
step. That is where railings are, and they are often too thin or too clear to see.
"""
import math

import numpy as np

from drone_planning.grid import SAME_FLOOR

HALF_WIDTH = 0.06       # m to each side of the middle
EXTRA = 0.08            # m longer at both ends, so that the squares at the very ends count too
MIDDLE, SIDE = 50, 90   # cost of a square in the middle of the lane, and at its side
BLOCKED = 100           # cost of a square that the drone may not enter


class Lane:

    def __init__(self, foot, head, width, landing, usual):
        """Foot and head are (x, y, height of the floor)."""
        self.foot, self.head, self.width = foot, head, width
        self.landing, self.usual = landing, usual
        self.length = math.dist(foot[:2], head[:2])
        self.way = ((head[0] - foot[0]) / self.length, (head[1] - foot[1]) / self.length)

    def ends(self):
        """Return the x and y of both ends, landings included."""
        return [tuple(p + along * w for p, w in zip(self.foot[:2], self.way))
                for along in (-self.landing, self.length + self.landing)]

    def railings(self, level):
        """Return the (x, y) ends of each railing on the floor at this level."""
        above = abs(self.head[2] - level) < SAME_FLOOR
        if not above and abs(self.foot[2] - level) >= SAME_FLOOR:
            return []
        out = -self.way[1] * self.width / 2, self.way[0] * self.width / 2
        a, b, c, d = ((x + side * out[0], y + side * out[1]) for (x, y, _), side in
                      ((self.foot, 1), (self.head, 1), (self.foot, -1), (self.head, -1)))
        return [(a, b), (c, d)] + ([(a, c)] if above else [])

    def along(self, places):
        """Return how far along the stairs places are, and how far to the side, in metres."""
        x, y = np.asarray(places, float).reshape(-1, 2).T - np.reshape(self.foot[:2], (2, 1))
        return x * self.way[0] + y * self.way[1], y * self.way[0] - x * self.way[1]

    def beside(self, places, reach):
        """Return which places are this close to the lane, seen from above."""
        along, aside = self.along(places)
        return ((np.abs(aside) < reach) & (along > -self.landing)
                & (along < self.length + self.landing))

    def facing(self, heading):
        """Return the direction of the stairs, up or down, that is nearest to a heading."""
        up = math.atan2(self.way[1], self.way[0])
        return up if math.cos(heading - up) >= 0 else up + math.pi

    def in_the_way(self, places, radius):
        """
        Return which places on the lane or beside it a drone in the middle of it would touch.

        Anything further to the side is the railing or the edge of the floor. Places away from the
        lane always count.
        """
        _, aside = self.along(places)
        return ~self.beside(places, self.width / 2 + 0.1) | (np.abs(aside) < radius)

    def height(self, along):
        """Return the height of the lane at some distances along the stairs."""
        low, high = self.foot[2], self.head[2]
        return low + (high - low) * np.clip(along / self.length, 0.0, 1.0) + self.usual

    def paint(self, cost, heights, places):
        """
        Mark the lane as free in a stack of safety maps.

        cost is (layer, row, column), heights are those of the layers, and places are the middles
        of the squares, as rows of x and y.
        """
        along, aside = self.along(places)
        inside = np.flatnonzero((np.abs(aside) <= HALF_WIDTH)
                                & (along >= -self.landing - EXTRA)
                                & (along <= self.length + self.landing + EXTRA))
        price = MIDDLE + (SIDE - MIDDLE) * np.abs(aside[inside]) / HALF_WIDTH
        height = self.height(along[inside])
        # On the slope the drone is between two layers, and needs both.
        near = 1.25 * (heights[1] - heights[0])
        for layer, level in zip(cost, heights):
            use = np.abs(height - level) <= near
            layer.reshape(-1)[inside[use]] = price[use].astype(np.int8)
        # Rise along the steps, not before them: the edge of the next floor hangs above the first
        # few. So there is no way over the lane on the stairs, and it costs more just before them.
        strip = np.abs(aside) <= self.width / 2
        before = np.flatnonzero(strip & (along <= 0.0) & (along >= -self.landing - EXTRA))
        stairs = np.flatnonzero(strip & (along > 0.0) & (along <= self.length))
        lane = self.height(along[stairs])
        for layer, level in zip(cost, heights):
            if self.foot[2] + self.usual + near < level < self.head[2]:
                here = layer.reshape(-1)[before]
                layer.reshape(-1)[before] = np.where((here >= 0) & (here < SIDE), SIDE, here)
                layer.reshape(-1)[stairs[level - lane > near]] = BLOCKED
