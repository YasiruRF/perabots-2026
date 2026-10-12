"""Section 2: maze exploration, tile counting and majority-colour decision.

Rulebook: 9x4 maze of 25 cm cells, blue/green tiles at some dead ends.
Explore, count tiles, go to the end cell, then within 3 s light the
majority-colour LED and stop. Must not rely on the maze layout.
"""

import perception


class Maze:
    def __init__(self):
        self.blue_tiles = 0
        self.green_tiles = 0
        # TODO: your Section 2 state (e.g. cell map, visited cells, current cell/heading)

    def step(self, r):
        """Called every control step with hardware.Readings.

        Return (left_speed, right_speed, finished). Set finished=True once the
        robot is fully inside the end cell.
        """
        # ---------------------------------------------------------------
        # TODO: YOUR MAZE EXPLORATION ALGORITHM HERE
        # (count tiles with perception.floor_color(r.floor_rgb) - count each tile once)
        # ---------------------------------------------------------------
        return 0.0, 0.0, False

    def majority_color(self):
        """Return 'blue' or 'green'."""
        # ---------------------------------------------------------------
        # TODO: YOUR MAJORITY DECISION HERE (what if it's a tie / none seen?)
        # ---------------------------------------------------------------
        return 'blue' if self.blue_tiles > self.green_tiles else 'green'
