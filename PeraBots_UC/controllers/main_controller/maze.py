"""Section 2: explore the 9x4 maze, count blue/green tiles at dead ends, finish on the red end cell.

The explorer (navigator.py) maps with the distance beams and drives to the dead ends and unexplored paths nearest
the entrance first. The camera only spots coloured floor; the floor colour sensor decides:
  tile spotted         -> drive to it (a far one waits while closer unexplored paths remain)
  sensor on blue/green -> roll on to the tile centre, count it, carry on
  red                  -> remembered; once everything is explored, drive onto it, centre and finish
"""

import math

import perception
import vision
from config import COLOR_SENSOR_X, START_ZONE_CLEAR, TILE_SIZE, TILE_MERGE_DIST, TILE_MIN_COLUMNS, V_CENTRE, V_END, V_MAZE
from navigator import Explorer
from slam import wrap

CENTRE_DIST = TILE_SIZE / 2 + COLOR_SENSOR_X   # sensor first touches the tile edge: the axle must roll this far
FRONT_STOP_MM = 45          # a wall this close ends the roll early (dead-end tile)
LOST_STEPS = 3              # steps without the tile colour under the sensor before giving up the roll
NEAR_DIST = 0.30            # m, a spotted tile this close is visited at once; the final run is a straight approach
CHASE_STEPS = 300           # steps spent going for one spotted tile before dropping it (the camera re-adds it if real)
RED_RANGE, RED_MERGE = 0.5, 0.3   # m, camera red this close is accurate enough to remember; merge radius
GIVE_UP_STEPS = 400         # steps spent going for spotted tiles after exploring is over


class Maze:
    def __init__(self):
        self.blue_tiles = self.green_tiles = 0
        self.explorer = Explorer(camera='maze', v_max=V_MAZE, revisit_cost=1.5, retry=True, max_retries=2, inspect=1,
                                 away=-0.3, back_x=-0.10, visit_radius=0.10)
        self._tiles = []            # [x, y, colour] counted
        self._seen = []             # [x, y, colour] spotted, not counted yet
        self._dropped = []          # [x, y, colour] spotted but unreachable / not there: not chased again
        self._red = None            # [x, y, n, sure] end marker; sure = the floor sensor has been on it (camera guesses can be off)
        self._red_bad = []          # camera red guesses that turned out wrong (seen through a gap in a wall...)
        self._end_steps = 0
        self._chase = None          # spotted tile being driven to
        self._chase_steps = self._explored_steps = 0
        self._mode = 'explore'      # explore | centre | to_end | done
        self._color, self._streak, self._lost, self._tile_color = None, 0, 0, None
        self._entry = (0.0, 0.0, 0.0)   # x, y, heading when the sensor first touched the tile

    def step(self, r):
        """Return (left_speed, right_speed, finished); finished once centred on the red end cell."""
        ex = self.explorer
        left, right, status = ex.step(r)
        color = perception.floor_color(r.floor_rgb)
        self._streak = self._streak + 1 if color == self._color else 1
        self._color = color
        self._remember_red(color)
        self._spot_tiles()
        self._plan_end(status)
        if self._mode in ('explore', 'to_end'):
            self._maybe_centre(color)
        if self._mode == 'centre':
            left, right = self._roll(r, color, (left, right))
        return (0.0, 0.0, True) if self._mode == 'done' else (left, right, False)

    # ---- end cell ---------------------------------------------------------
    def _plan_end(self, status):
        """Once exploring is over and the spotted tiles are counted, drive to the red end cell."""
        ex, s = self.explorer, self.explorer.slam
        if self._mode == 'to_end':
            self._end_steps += 1
            if ex.approach_failed or self._end_steps > 2 * CHASE_STEPS or (self._end_steps > CHASE_STEPS and not self._red[3]):
                ex.approach_failed = False             # no red there, or no way to it: forget it and search the floor
                self._red_bad.append(self._red)
                self._red, self._mode, ex.target, ex.approach = None, 'explore', None, False
                ex.inspect = 2
                return
            ex.target = (self._red[0], self._red[1])
            ex.approach = not self._red[3] and math.hypot(ex.target[0] - s.x, ex.target[1] - s.y) < NEAR_DIST
            return
        if self._mode != 'explore' or status != 'explored':
            self._explored_steps = 0
            return
        self._explored_steps += 1
        if self._seen and self._explored_steps < GIVE_UP_STEPS:
            return                                          # a spotted tile is still to count (_pick_tile heads there)
        if self._red:
            self._mode, self._end_steps = 'to_end', 0
        elif ex.inspect < 2:                                # no red seen: drive over all floor to find it
            ex.inspect, ex.retries = 2, 0

    def _remember_red(self, color):
        s = self.explorer.slam
        if color == 'red' and self._streak >= 2 and math.hypot(s.x, s.y) > START_ZONE_CLEAR:
            self._red = [*self._sensor_point(), 1, True]    # (the entrance tile is red too: ignore red near the start)
            return
        if self._red and self._red[3]:
            return
        for x, y, d in self.explorer.red_points:
            if d > RED_RANGE or math.hypot(x, y) <= START_ZONE_CLEAR + 1.5 * vision.range_error(d):
                continue
            if any(math.hypot(x - b[0], y - b[1]) < RED_MERGE for b in self._red_bad):
                continue
            if self._red is None:
                self._red = [x, y, 1, False]
            elif math.hypot(x - self._red[0], y - self._red[1]) < RED_MERGE:
                self._red[2] += 1
                self._red[0] += (x - self._red[0]) / self._red[2]
                self._red[1] += (y - self._red[1]) / self._red[2]

    # ---- spotted tiles ----------------------------------------------------
    def _sensor_point(self):
        s = self.explorer.slam
        return s.x + COLOR_SENSOR_X * math.cos(s.theta), s.y + COLOR_SENSOR_X * math.sin(s.theta)

    def _counted(self, x, y, color=None):
        return any((color is None or t[2] == color) and math.hypot(x - t[0], y - t[1]) < TILE_MERGE_DIST for t in self._tiles)

    def _spot_tiles(self):
        groups = {}
        for x, y, d, color in self.explorer.tiles_seen:
            groups.setdefault(color, []).append((x, y))
        for color, pts in groups.items():
            if len(pts) >= TILE_MIN_COLUMNS:
                x, y = pts[len(pts) // 2]
                if not self._counted(x, y, color) and not any(t[2] == color and math.hypot(x - t[0], y - t[1]) < 2 * TILE_MERGE_DIST
                                                              for t in self._seen + self._dropped):
                    self._seen.append([x, y, color])
        if self._mode == 'explore':
            self._pick_tile()

    def _pick_tile(self):
        """Go for the nearest spotted tile, unless it is far and an unexplored path lies closer: explore that first."""
        ex, s = self.explorer, self.explorer.slam
        if self._chase is not None and self._chase not in self._seen:
            self._chase = None                              # counted or dropped
        if self._chase is None:
            if not self._seen:
                ex.target = None
                return
            tile = min(self._seen, key=lambda t: math.hypot(t[0] - s.x, t[1] - s.y))
            dt = math.hypot(tile[0] - s.x, tile[1] - s.y)
            if dt > NEAR_DIST and ex.goal is not None and ex.target is None:
                gx, gy = s.center(ex.goal)
                if math.hypot(gx - s.x, gy - s.y) < dt:
                    return
            self._chase, self._chase_steps = tile, 0
        self._chase_steps += 1
        ex.target = (self._chase[0], self._chase[1])
        ex.approach = math.hypot(ex.target[0] - s.x, ex.target[1] - s.y) < NEAR_DIST
        if self._chase_steps > CHASE_STEPS or ex.approach_failed:   # unreachable, or no colour found at the spot
            ex.approach_failed = False
            self._seen.remove(self._chase)
            self._dropped.append(self._chase)
            self._chase, ex.target, ex.approach = None, None, False

    # ---- rolling onto a tile ----------------------------------------------
    def _maybe_centre(self, color):
        s = self.explorer.slam
        if self._streak < 2:
            return
        if self._mode == 'to_end':
            if color != 'red' or math.hypot(s.x, s.y) <= START_ZONE_CLEAR:
                return
        elif color not in ('blue', 'green') or self._counted(*self._sensor_point()):
            return
        self._mode, self._lost, self._tile_color = 'centre', 0, color
        self._entry = (s.x, s.y, s.theta)
        self.explorer.target = None

    def _roll(self, r, color, explorer_cmd):
        """Roll straight on until the axle is over the tile centre; count blue/green, or finish on red."""
        ex, s = self.explorer, self.explorer.slam
        red = self._tile_color == 'red'
        self._lost = self._lost + 1 if color != self._tile_color else 0
        if self._lost >= LOST_STEPS:                        # grazed the tile edge: not on it
            self._mode = 'to_end' if red else 'explore'
            return explorer_cmd
        x0, y0, th0 = self._entry
        if math.hypot(s.x - x0, s.y - y0) >= CENTRE_DIST or r.front < FRONT_STOP_MM:
            if red:
                self._mode = 'done'
                return 0.0, 0.0
            self._count_tile()
            self._mode, self._chase = 'explore', None
            ex.goal, ex.path, ex.target = None, [], None
            return 0.0, 0.0
        return ex._aim(r, wrap(th0 - s.theta), V_END if red else V_CENTRE, cap=False)

    def _count_tile(self):
        s = self.explorer.slam
        color = self._tile_color
        if self._counted(s.x, s.y, color):
            return
        self._tiles.append([s.x, s.y, color])
        self._seen = [t for t in self._seen if not (t[2] == color and math.hypot(s.x - t[0], s.y - t[1]) < 2 * TILE_MERGE_DIST)]
        if color == 'blue':
            self.blue_tiles += 1
        else:
            self.green_tiles += 1

    @property
    def tiles(self):
        """[x, y, colour] of every counted tile, in counting order."""
        return self._tiles

    def majority_color(self):
        """'blue' or 'green' (a tie, or no tiles, gives 'green')."""
        return 'blue' if self.blue_tiles > self.green_tiles else 'green'
