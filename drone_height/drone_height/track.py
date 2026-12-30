"""
Keep track of the height while things pass by underneath. Only maths here, no ROS.

A rangefinder measures the distance down to whatever is below: the floor, or a table. Used as
the height, flying over a table would look like sinking, and PX4 would climb. So this also
remembers the level of the surface below, and:

    height = level of the surface + distance down to it

When the distance jumps, either the drone or the surface has changed. PX4's vertical speed
settles which: a drone cannot move 75 cm in a fiftieth of a second, so it was the surface.

Going up stairs, every step is a new surface and adds a small error. Over the edge of a step it is
worse: the readings jump between two steps. But if the steps have been found, the level of each one
is known. So there, each reading is compared with the known steps right below. The landings at both
ends are floor, at a height that is known too.

Heights and levels are in metres, up, measured from PX4's own zero.
"""
import math

STAIRS = 'stairs'
EDGE = 0.15         # m past the last step where the landing begins
ASIDE = 0.35        # m to each side of the middle that is surely landing
NEAR_EDGE = 0.12    # m from the edge of a step where the beam may hit either side of it
# m, a reading further from all steps below is not one of those. This must be less than half a
# step, or a reading of one step could be taken for the next one.
MOST_OFF = 0.08


def zone(foot, head, landing, place):
    """
    Return what is below a place: STAIRS, a landing's height above the first floor, or None.

    foot and head are (x, y, height) of marked stairs, and place is (x, y).
    """
    length = math.dist(foot[:2], head[:2])
    if length == 0.0:
        return None
    way = (head[0] - foot[0]) / length, (head[1] - foot[1]) / length
    x, y = place[0] - foot[0], place[1] - foot[1]
    along, aside = x * way[0] + y * way[1], abs(y * way[0] - x * way[1])
    if aside > ASIDE:
        return None
    if -EDGE <= along <= length + EDGE:
        return STAIRS
    if -landing - EDGE < along < 0.0:
        return foot[2]
    if length < along < length + landing + EDGE:
        return head[2]
    return None


def steps_below(foot, head, count, place):
    """
    Return the levels, above the first floor, that a beam may hit near a place on the stairs.

    That is one level over the middle of a step, and two near an edge. count is the number of
    steps, where the last step up is the one onto the next floor.
    """
    length = math.dist(foot[:2], head[:2])
    if count < 2 or length == 0.0:
        return []
    deep, high = length / (count - 1), (head[2] - foot[2]) / count
    along = ((place[0] - foot[0]) * (head[0] - foot[0])
             + (place[1] - foot[1]) * (head[1] - foot[1])) / length
    numbers = {min(max(math.floor((along + off) / deep) + 1, 0), count)
               for off in (-NEAR_EDGE, NEAR_EDGE)}
    return [foot[2] + number * high for number in sorted(numbers)]


class HeightTrack:

    def __init__(self, jump=0.12, confirm=3, gain=0.3, settle=10.0, furthest=0.4, shift=0.1,
                 fastest=0.2):
        self.jump = jump            # m, a bigger change than this is a new surface
        self.confirm = confirm      # readings in a row before believing in a new surface
        self.gain = gain            # how much of each reading to use: 1 is all, noise included
        self.settle = settle        # s to follow PX4's height on the ground
        self.furthest = furthest    # m, a landing further off than this is on another floor
        self.shift = shift          # m/s, how fast the height is corrected over a landing
        self.fastest = fastest      # m/s, how fast readings may correct the height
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

    def correct(self, off, step):
        """
        Move the height towards what a reading says, but only slowly.

        Across an edge the readings may slide from one surface to the next. PX4's speed is only a
        few cm/s off, so a faster change than that is the surface, not the drone.
        """
        most = self.fastest * step
        self.height += min(max(self.gain * off, -most), most)

    def update(self, time, distance, climb_rate, below=None, steps=()):
        """
        Use a new distance down, in m, and PX4's vertical speed, in m/s, up.

        below is what zone() says about the place, and steps what steps_below() does.
        """
        if self.height is None or time <= self.time:
            return
        step = time - self.time
        self.height += climb_rate * step
        self.time = time
        if below not in (None, STAIRS):
            off = self.floor + below - self.surface
            if abs(off) < self.furthest:        # slowly, so that the drone does not jump
                self.surface += min(max(off, -self.shift * step), self.shift * step)
        level = self.height - distance
        if below == STAIRS and steps:
            known = min((self.floor + step for step in steps), key=lambda one: abs(one - level))
            if abs(known - level) < MOST_OFF:
                self.surface, self.new = known, []
                self.correct(known - level, step)
                return
        if abs(level - self.surface) < self.jump:
            self.new = []
            self.correct(self.surface - level, step)
            return
        # Not what was below before. Fly on by speed alone until a few readings agree.
        if self.new and abs(level - self.new[-1]) > self.jump / 2:
            self.new = []
        self.new.append(level)
        if len(self.new) >= self.confirm:
            level = sum(self.new) / len(self.new)
            # Back over the floor: use its known level, so that errors never add up.
            # But on the stairs it is a step, even if it seems to be as low as the floor.
            known = below != STAIRS and abs(level - self.floor) < self.jump
            self.surface = self.floor if known else level
            self.new = []
