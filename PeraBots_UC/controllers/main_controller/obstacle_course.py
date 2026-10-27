"""Section 1: autonomous obstacle navigation (white floor, 10 cm cubes).

Rulebook: start in the 25x25 cm start zone, reach the transition zone to
Section 2 with minimal time, distance and collisions. Must not rely on the
obstacle layout - the evaluation arena is different.

Navigation: SLAM map + frontier exploration (navigator.Explorer). The transition zone is
recognised by the red floor tile; the start zone is red too, so red only counts once the
robot is START_ZONE_CLEAR away from where it started.
"""

import math

import perception
from config import START_ZONE_CLEAR
from navigator import Explorer


class ObstacleCourse:
    def __init__(self):
        self.explorer = Explorer('section1')
        self._red_seen = 0

    def step(self, r):
        """Called every control step with hardware.Readings.

        Return (left_speed, right_speed, finished). Set finished=True once the
        robot is in the transition zone (e.g. red tile seen by the colour sensor).
        """
        left, right, _ = self.explorer.step(r)
        s = self.explorer.slam
        red = perception.floor_color(r.floor_rgb) == 'red'
        self._red_seen = self._red_seen + 1 if red and math.hypot(s.x, s.y) > START_ZONE_CLEAR else 0
        return left, right, self._red_seen >= 2
