"""
Turn SLAM's occasional position fixes into a steady one that PX4 can use.

PX4 needs a new position many times a second, but SLAM only gives one now and then. Between
fixes, the last one is carried forward by the speed and turn rate since it was measured.

Never carry it forward with PX4's own position instead. PX4 would then be told that every
correction it makes has moved the drone, and it would keep correcting for ever.

Positions are ROS map coordinates: x, y in metres and yaw in radians, anticlockwise.
"""
import bisect
from collections import deque
import math

HISTORY = 200       # motion samples kept, about 5 s: how late a fix may arrive


class SlamTrack:

    def __init__(self, timeout):
        self.timeout = timeout          # s without a fix before giving up
        self.track = deque(maxlen=HISTORY)   # time, x, y, yaw, PX4's yaw
        self.fix = None

    def add_motion(self, time, vx, vy, yaw_rate, px4_yaw):
        """Add up PX4's speed (in PX4's own idea of x and y) and turn rate."""
        if self.track:
            last_time, x, y, yaw, _ = self.track[-1]
            dt = time - last_time
            if dt <= 0.0:
                return
            self.track.append(
                (time, x + vx * dt, y + vy * dt, yaw + yaw_rate * dt, px4_yaw))
        else:
            self.track.append((time, 0.0, 0.0, 0.0, px4_yaw))

    def add_fix(self, time, x, y, yaw):
        """Store where SLAM says the drone was at this time."""
        if not self.track or time < self.track[0][0]:
            return
        i = bisect.bisect_right([t[0] for t in self.track], time) - 1
        self.fix = (time, x, y, yaw, self.track[i])

    def position(self):
        """Return x, y and yaw now, or None if there is no recent fix."""
        if self.fix is None or self.track[-1][0] - self.fix[0] > self.timeout:
            return None
        _, x, y, yaw, (_, x0, y0, yaw0, px4_yaw) = self.fix
        _, x1, y1, yaw1, _ = self.track[-1]
        dx, dy = x1 - x0, y1 - y0
        # PX4 may disagree with SLAM about which way x points: turn the movement to match.
        c, s = math.cos(yaw - px4_yaw), math.sin(yaw - px4_yaw)
        return x + c * dx - s * dy, y + s * dx + c * dy, yaw + yaw1 - yaw0
