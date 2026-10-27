"""Section 2: maze exploration, tile counting and majority-colour decision.

Rulebook: 9x4 maze of 25 cm cells, blue/green tiles at some dead ends.
Explore, count tiles, go to the end cell, then within 3 s light the
majority-colour LED and stop. Must not rely on the maze layout.
"""

import math

import perception
from config import COLOR_SENSOR_X, TILE_MERGE_DIST
from navigator import Explorer


class Maze:
    def __init__(self):
        self.blue_tiles = 0
        self.green_tiles = 0
        self.explorer = Explorer('section2')
        self._tiles = []            # (x, y) of every coloured tile already counted
        self._last_color, self._streak = None, 0

    def step(self, r):
        """Called every control step with hardware.Readings.

        Return (left_speed, right_speed, finished). Set finished=True once the
        robot is fully inside the end cell.
        """
        left, right, _status = self.explorer.step(r)   # _status == 'explored' when no frontier is left
        self._count_tile(r)
        self.explorer.info.update(floor=self._last_color, blue=self.blue_tiles, green=self.green_tiles)
        # TODO: go to the end cell once exploration is done (finished=True); not implemented yet
        return left, right, False

    def _count_tile(self, r):
        """Count a blue/green tile once (2 consecutive readings, merged by position)."""
        color = perception.floor_color(r.floor_rgb)
        self._streak = self._streak + 1 if color == self._last_color else 1
        self._last_color = color
        if color not in ('blue', 'green') or self._streak < 2:
            return
        s = self.explorer.slam
        x = s.x + COLOR_SENSOR_X * math.cos(s.theta)
        y = s.y + COLOR_SENSOR_X * math.sin(s.theta)
        if any(math.hypot(x - tx, y - ty) < TILE_MERGE_DIST for tx, ty in self._tiles):
            return
        self._tiles.append((x, y))
        if color == 'blue':
            self.blue_tiles += 1
        else:
            self.green_tiles += 1

    def majority_color(self):
        """Return 'blue' or 'green'."""
        # ---------------------------------------------------------------
        # TODO: YOUR MAJORITY DECISION HERE (what if it's a tie / none seen?)
        # ---------------------------------------------------------------
        return 'blue' if self.blue_tiles > self.green_tiles else 'green'
