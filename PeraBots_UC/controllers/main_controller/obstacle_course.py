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


class ObstacleCourse:
    def __init__(self):
        self.explorer = Explorer('section1', camera='floor', v_max=V_MAX, v_boost=V_TARGET, retry=True)
        self._red_seen = 0
        self._target_age = 0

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
        self.explorer.info.update(floor=perception.floor_color(r.floor_rgb), dist_from_start='%.2f' % math.hypot(s.x, s.y),
                                  red_seen=self._red_seen)
        return left, right, self._red_seen >= 2

    def _aim_at_red(self):
        """Drive towards red floor seen by the camera, unless it may be the red start zone.

        Red points whose range uncertainty reaches into the start zone are ignored; the nearest
        remaining red point becomes the explorer's target (kept briefly if the red goes out of view).
        """
        best = None
        for x, y, d in self.explorer.red_points:
            if math.hypot(x, y) < START_ZONE_CLEAR + 1.5 * vision.range_error(d):
                continue
            if best is None or d < best[2]:
                best = (x, y, d)
        if best:
            self.explorer.target, self._target_age = best[:2], 0
        else:
            self._target_age += 1
            if self._target_age > 30:
                self.explorer.target = None
