"""Section 1: autonomous obstacle navigation (white floor, 10 cm cubes).

Rulebook: start in the 25x25 cm start zone, reach the transition zone to
Section 2 with minimal time, distance and collisions. Must not rely on the
obstacle layout - the evaluation arena is different.
"""

import perception


class ObstacleCourse:
    def __init__(self):
        # TODO: your Section 1 state (e.g. target heading, current manoeuvre)
        pass

    def step(self, r):
        """Called every control step with hardware.Readings.

        Return (left_speed, right_speed, finished). Set finished=True once the
        robot is in the transition zone (e.g. red tile seen by the colour sensor).
        """
        # ---------------------------------------------------------------
        # TODO: YOUR SECTION 1 OBSTACLE-AVOIDANCE ALGORITHM HERE
        # ---------------------------------------------------------------
        return 0.0, 0.0, False
