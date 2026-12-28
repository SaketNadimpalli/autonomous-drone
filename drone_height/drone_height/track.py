"""
Keep track of the height while things pass by underneath. Only maths here, no ROS.

A rangefinder measures the distance down to whatever is below: the floor, or a table. Used as
the height, flying over a table would look like sinking, and PX4 would climb. So this also
remembers the level of the surface below, and:

    height = level of the surface + distance down to it

When the distance jumps, either the drone or the surface has changed. PX4's vertical speed
settles which: a drone cannot move 75 cm in a fiftieth of a second, so it was the surface.

Heights and levels are in metres, up, measured from PX4's own zero.
"""


class HeightTrack:

    def __init__(self, jump=0.12, confirm=3, gain=0.3, settle=10.0):
        self.jump = jump            # m, a bigger change than this is a new surface
        self.confirm = confirm      # readings in a row before believing in a new surface
        self.gain = gain            # how much of each reading to use: 1 is all, noise included
        self.settle = settle        # s to follow PX4's height on the ground
        self.height = None
        self.floor = None           # level of the surface the drone took off from
        self.surface = None         # level of the surface below now
        self.time = None
        self.new = []               # levels seen that do not fit the surface

    def rest(self, time, distance, px4_height):
        """
        Agree with PX4's height while the drone is standing still on something.

        The barometer drifts on the ground. Moving everything along with it avoids a jump in
        height at the next takeoff. It must be slow: PX4's height rises by several cm when the
        motors start, although the drone has not moved.
        """
        if self.height is None:
            self.height = px4_height
            self.floor = self.surface = px4_height - distance
        else:
            shift = (px4_height - self.height) * min(1.0, (time - self.time) / self.settle)
            self.height += shift
            self.floor += shift
            self.surface += shift
        self.time = time
        self.new = []

    def update(self, time, distance, climb_rate):
        """Use a new distance down, in m, and PX4's vertical speed, in m/s, up."""
        if self.height is None or time <= self.time:
            return
        self.height += climb_rate * (time - self.time)
        self.time = time
        level = self.height - distance
        if abs(level - self.surface) < self.jump:
            self.new = []
            self.height += self.gain * (self.surface - level)
            return
        # Not what was below before. Fly on by speed alone until a few readings agree.
        if self.new and abs(level - self.new[-1]) > self.jump / 2:
            self.new = []
        self.new.append(level)
        if len(self.new) >= self.confirm:
            level = sum(self.new) / len(self.new)
            # Back over the floor: use its known level, so that errors never add up.
            self.surface = self.floor if abs(level - self.floor) < self.jump else level
            self.new = []
