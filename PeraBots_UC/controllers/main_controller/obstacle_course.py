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
import vision
from config import START_ZONE_CLEAR, V_MAX, V_TARGET
from navigator import Explorer

APPROACH_DIST = 0.5     # m from the red goal at which the straight final run starts


class ObstacleCourse:
    def __init__(self):
        self.explorer = Explorer('section1', camera='floor', v_max=V_MAX, v_boost=V_TARGET, retry=True, greedy=True,
                                 scan_at_decisions=True, away_from_start=True)
        self._red_seen = 0
        self._red_goal = None

    def step(self, r):
        """Called every control step with hardware.Readings.

        Return (left_speed, right_speed, finished). Set finished=True once the
        robot is in the transition zone (e.g. red tile seen by the colour sensor).
        """
        self._aim_at_red()
        left, right, _ = self.explorer.step(r)
        s = self.explorer.slam
        red = perception.floor_color(r.floor_rgb) == 'red'
        self._red_seen = self._red_seen + 1 if red and math.hypot(s.x, s.y) > START_ZONE_CLEAR else 0
        self.explorer.flags = [(0.0, 0.0, 'start')] + ([(self._red_goal[0], self._red_goal[1], 'red?')] if self._red_goal else [])
        self.explorer.info.update(floor=perception.floor_color(r.floor_rgb), dist_from_start='%.2f' % math.hypot(s.x, s.y),
                                  red_seen=self._red_seen)
        return left, right, self._red_seen >= 2

    def _aim_at_red(self):
        """Remember where red floor was seen and keep heading for it until the floor sensor confirms it.

        Red points whose range uncertainty reaches into the start zone are ignored (may be the red
        start marker). The camera is blind to the last ~11 cm and the tile is only 12 cm deep, so the
        goal is never forgotten when red leaves the view; within APPROACH_DIST the explorer makes a
        straight final run (ignoring side beams that only see the doorway walls).
        """
        ex = self.explorer
        if ex.approach_failed:                      # crept to the goal point without finding red there
            ex.approach_failed, self._red_goal = False, None
        pts = [(x, y, d) for x, y, d in ex.red_points
               if math.hypot(x, y) >= START_ZONE_CLEAR + 1.5 * vision.range_error(d)]
        if pts:
            dmin = min(p[2] for p in pts)
            near = [p for p in pts if p[2] <= dmin + 0.3]       # the nearest red patch
            self._red_goal = (sum(p[0] for p in near) / len(near), sum(p[1] for p in near) / len(near))
        s = ex.slam
        ex.target = self._red_goal
        ex.approach = bool(self._red_goal) and math.hypot(self._red_goal[0] - s.x, self._red_goal[1] - s.y) < APPROACH_DIST
