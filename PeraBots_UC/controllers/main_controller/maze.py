"""Section 2: maze exploration, tile counting and majority-colour decision.

Rulebook: 9x4 maze of 25 cm cells, blue/green tiles at some dead ends.
Explore, count tiles, go to the end cell, then within 3 s light the
majority-colour LED and stop. Must not rely on the maze layout.

Exploration is navigator.Explorer (flood-fill planning over the SLAM map, with a memory of ground
already driven so it prefers new paths). On top of that this module handles coloured tiles:
  camera sights a tile  -> flagged as 'seen'. A near tile (or one with no unexplored path closer than it)
                           becomes the explorer's target; for a far tile, unexplored paths that are closer
                           than the tile are explored first
  floor sensor on tile  -> centre mode: creep until the robot centre is over the tile centre
  centred               -> mark (count + flag), pause, turn around, carry on exploring
Red floor far from the entrance is flagged as the end marker, but it is NOT visited while tiles are
still unmarked. Only once exploration is finished and every sighted tile is marked does the robot drive
to the red end cell, centre on it and report finished (main_controller then lights the majority LED).
LEDs are never touched here: the rulebook allows them only for that final indication.
"""

import math

import perception
import vision
from config import (COLOR_SENSOR_X, START_ZONE_CLEAR, TILE_SIZE, TILE_MERGE_DIST,
                    TILE_MIN_COLUMNS, TILE_MARK_STEPS, V_CENTRE, V_END, V_MAZE)
from navigator import Explorer, K_CENTRE_MAZE
from slam import wrap

USE_CAMERA = True           # True: camera range estimates for tiles/red/inspected floor; False: floor colour sensor only
BACK_LIMIT = -0.10          # m behind the start pose: the way out of the maze, never driven
AWAY = -0.7
REVISIT_COST = 1.5          # extra path cost for ground already driven (prefer new paths)
CENTRE_DIST = TILE_SIZE / 2 + COLOR_SENSOR_X   # sensor first sees the tile edge: axle must travel this far
LOST_STEPS = 3              # steps without tile colour under the sensor before giving up centring
FRONT_STOP_MM = 45          # a wall this close ends centring early (dead-end tile)
TURN_RATE = 2.0             # rad/s while turning around on the tile
TURN_DONE = 0.08            # rad
K_HEADING, K_LATERAL = 2.0, 6.0
SIDE_VALID_MM = 300         # side readings beyond this are openings, not walls: ignore for centring
RED_FLAG_RANGE = 0.5        # m, only camera red this close is accurate enough to flag
RED_MERGE = 0.3             # m
TILE_NEAR_DIST = 0.30       # m, a sighted tile this close is visited at once (nothing is worth detouring for)
TILE_APPROACH_DIST = 0.30   # m, within this of a sighted tile the final run is a straight approach
CHASE_STEPS = 300           # steps chasing one sighted tile before it is dropped (the camera re-adds it if real)
GIVE_UP_STEPS = 400         # steps spent chasing sighted tiles after exploring before we stop insisting


class Maze:
    def __init__(self):
        self.blue_tiles = 0
        self.green_tiles = 0
        self.explorer = Explorer('section2', camera='maze' if USE_CAMERA else None, v_max=V_MAZE, revisit_cost=REVISIT_COST, retry=True, max_retries=2, inspect=True, away=AWAY, back_x=BACK_LIMIT,
                                 centre_gain=K_CENTRE_MAZE)
        self._tiles = []            # [x, y, colour] of tiles marked (robot was centred on them)
        self._seen = []             # [x, y, colour] tiles sighted by the camera but not yet marked
        self._red = None            # [x, y, n] end-marker flag
        self._chase = None          # the sighted tile we have committed to visiting
        self._chase_steps = 0
        self._last_color, self._streak = None, 0
        self._mode = 'explore'      # 'explore' -> 'centre' -> 'mark' -> 'turn' -> 'explore'; 'to_end' -> 'centre' -> 'done'
        self._explored_steps = 0
        self._entry = (0.0, 0.0, 0.0)   # x, y, heading when the sensor first touched the tile
        self._tile_color = None
        self._lost = 0
        self._mark_left = 0
        self._turn_goal = 0.0

    def step(self, r):
        """Called every control step with hardware.Readings.

        Return (left_speed, right_speed, finished). Set finished=True once the
        robot is fully inside the end cell.
        """
        left, right, _status = self.explorer.step(r)   # _status == 'explored' when no frontier is left
        color = perception.floor_color(r.floor_rgb)
        self._streak = self._streak + 1 if color == self._last_color else 1
        self._last_color = color
        self._flag_red(color)
        self._see_tiles()
        self._plan_end(_status)
        if self._mode in ('explore', 'to_end'):
            self._maybe_start_centring(color)
        if self._mode in ('centre', 'mark', 'turn'):
            left, right = self._tile_command(r, color, (left, right))
        elif self._mode == 'done':
            left, right = 0.0, 0.0
        self._publish_flags()
        self.explorer.info.update(floor=color, mode=self._mode, blue=self.blue_tiles, green=self.green_tiles,
                                  seen=len(self._seen), tiles_in_view=len(self.explorer.tiles_seen),
                                  end_flag=('%.2f,%.2f,n%d' % tuple(self._red)) if self._red else 'no')
        return left, right, self._mode == 'done'

    # ---- end cell (red marker) ---------------------------------------------
    def _plan_end(self, status):
        """Visit the red end cell only after exploring is finished and all sighted tiles are marked."""
        if self._mode == 'to_end':
            self.explorer.target = (self._red[0], self._red[1])
            return
        if self._mode != 'explore' or status != 'explored':
            self._explored_steps = 0
            return
        self._explored_steps += 1
        if self._seen and self._explored_steps < GIVE_UP_STEPS:
            far = min(self._seen, key=lambda t: math.hypot(t[0] - self.explorer.slam.x, t[1] - self.explorer.slam.y))
            self.explorer.target = (far[0], far[1])            # a sighted tile still to mark: go there first
            return
        if self._red:
            self._mode = 'to_end'
            self.explorer.target, self.explorer.approach = (self._red[0], self._red[1]), False

    # ---- helpers ---------------------------------------------------------
    def _sensor_point(self):
        s = self.explorer.slam
        return s.x + COLOR_SENSOR_X * math.cos(s.theta), s.y + COLOR_SENSOR_X * math.sin(s.theta)

    def _on_marked_tile(self, x, y, color=None):
        return any((color is None or t[2] == color) and math.hypot(x - t[0], y - t[1]) < TILE_MERGE_DIST
                   for t in self._tiles)

    def _publish_flags(self):
        flags = [(0.0, 0.0, 'entrance')] + [(t[0], t[1], t[2]) for t in self._tiles] + [(t[0], t[1], t[2] + '?') for t in self._seen]
        if self._red:
            flags.append((self._red[0], self._red[1], 'red'))
        self.explorer.flags = flags

    # ---- tile sighting (camera) -------------------------------------------
    def _see_tiles(self):
        """Camera: tiles seen in enough columns are flagged; then pick which one (if any) to drive to."""
        groups = {}
        for x, y, d, color in self.explorer.tiles_seen:
            groups.setdefault(color, []).append((x, y, d))
        for color, pts in groups.items():
            if len(pts) < TILE_MIN_COLUMNS:
                continue
            x, y, d = min(pts, key=lambda p: p[2])        # nearest visible edge of the tile
            if self._on_marked_tile(x, y, color):
                continue
            if not any(t[2] == color and math.hypot(x - t[0], y - t[1]) < 2 * TILE_MERGE_DIST for t in self._seen):
                self._seen.append([x, y, color])
        if self._mode == 'explore':
            self._choose_tile_target()

    def _choose_tile_target(self):
        """Visit a sighted tile now, or first explore the unexplored paths that are closer than it.

        Once committed to a tile we keep going (the explorer's goal is then the tile itself, so the
        frontier test below is only meaningful while no target is set).
        """
        ex, s = self.explorer, self.explorer.slam
        if self._chase is not None and self._chase not in self._seen:
            self._chase = None                              # marked (or dropped): free to choose again
        if self._chase is None:
            if not self._seen:
                ex.target = None
                return
            tile = min(self._seen, key=lambda t: math.hypot(t[0] - s.x, t[1] - s.y))
            dt = math.hypot(tile[0] - s.x, tile[1] - s.y)
            if dt > TILE_NEAR_DIST and ex.goal is not None and ex.target is None:
                gx, gy = s.center(ex.goal)
                if math.hypot(gx - s.x, gy - s.y) < dt:
                    return                                  # a closer unexplored path: explore it first
            self._chase, self._chase_steps = tile, 0
        self._chase_steps += 1
        if self._chase_steps > CHASE_STEPS:
            self._seen.remove(self._chase)
            self._chase, ex.target = None, None
            return
        ex.target = (self._chase[0], self._chase[1])
        # close to the tile: drive straight on (creeping past the estimate) until the floor sensor is on it
        ex.approach = math.hypot(ex.target[0] - s.x, ex.target[1] - s.y) < TILE_APPROACH_DIST
        if ex.approach_failed:                              # crept the whole way without finding the colour: drop it
            ex.approach_failed = False
            self._seen.remove(self._chase)
            self._chase, ex.target, ex.approach = None, None, False

    # ---- red end marker flag ----------------------------------------------
    def _flag_red(self, color):
        s = self.explorer.slam
        pts = []
        for x, y, d in self.explorer.red_points:
            if d <= RED_FLAG_RANGE and math.hypot(x, y) > START_ZONE_CLEAR + 1.5 * vision.range_error(d):
                pts.append((x, y))
        if color == 'red' and self._streak >= 2 and math.hypot(s.x, s.y) > START_ZONE_CLEAR:
            pts.append(self._sensor_point())
        for x, y in pts:
            if self._red is None:
                self._red = [x, y, 1]
            elif math.hypot(x - self._red[0], y - self._red[1]) < RED_MERGE:
                self._red[2] += 1
                self._red[0] += (x - self._red[0]) / self._red[2]
                self._red[1] += (y - self._red[1]) / self._red[2]

    # ---- centre / mark / turn --------------------------------------------
    def _maybe_start_centring(self, color):
        s = self.explorer.slam
        if self._streak < 2:
            return
        if self._mode == 'to_end':
            if color != 'red' or math.hypot(s.x, s.y) <= START_ZONE_CLEAR:
                return                                    # (the entrance tile is red too)
        else:
            if color not in ('blue', 'green'):
                return
            x, y = self._sensor_point()
            if self._on_marked_tile(x, y):
                return                                    # already marked: just drive over it
        self._mode, self._tile_color, self._lost = 'centre', color, 0
        self._entry = (s.x, s.y, s.theta)
        self.explorer.target = None

    def _tile_command(self, r, color, explorer_cmd):
        s = self.explorer.slam
        if self._mode == 'centre':
            self._lost = self._lost + 1 if color != self._tile_color else 0
            if self._lost >= LOST_STEPS:                   # grazed the tile edge: not on it, resume
                self._mode = 'to_end' if self._tile_color == 'red' else 'explore'
                return explorer_cmd
            ex, ey, eth = self._entry
            if math.hypot(s.x - ex, s.y - ey) >= CENTRE_DIST or r.front < FRONT_STOP_MM:
                if self._tile_color == 'red':             # centred on the end cell: stop now, no pause
                    self._mode = 'done'
                    return 0.0, 0.0
                self._mode, self._mark_left = 'mark', TILE_MARK_STEPS
                self._mark_tile()
                return 0.0, 0.0
            lat = 0.0
            if r.left < SIDE_VALID_MM and r.right < SIDE_VALID_MM:
                lat = (r.left - r.right) / 1000.0          # more room on the left -> steer left
            w = K_HEADING * wrap(eth - s.theta) + K_LATERAL * lat
            # no speed cap from the front beams here: the wall behind a dead-end tile is within the usual braking
            # distance, which would stall the creep; FRONT_STOP_MM above ends it before anything is touched
            return self.explorer._wheels(V_END if self._tile_color == 'red' else V_CENTRE, w)
        if self._mode == 'mark':
            self._mark_left -= 1
            if self._mark_left <= 0:
                self._mode = 'turn'
                self._turn_goal = wrap(self._entry[2] + math.pi)
            return 0.0, 0.0
        err = wrap(self._turn_goal - s.theta)              # 'turn': face back the way we came
        if abs(err) < TURN_DONE:
            self._mode = 'explore'
            self.explorer.goal, self.explorer.path = None, []
            self.explorer.target, self._chase = None, None
            return explorer_cmd
        return self.explorer._wheels(0.0, TURN_RATE if err > 0 else -TURN_RATE)

    def _mark_tile(self):
        """Robot centre is over the tile centre: count it once and flag it."""
        s = self.explorer.slam
        color = self._tile_color
        if color == 'red':
            return
        if self._on_marked_tile(s.x, s.y, color):
            return
        self._tiles.append([s.x, s.y, color])
        self._seen = [t for t in self._seen if not (t[2] == color and math.hypot(s.x - t[0], s.y - t[1]) < 2 * TILE_MERGE_DIST)]
        if color == 'blue':
            self.blue_tiles += 1
        else:
            self.green_tiles += 1

    def majority_color(self):
        """Return 'blue' or 'green' (a tie, or no tiles seen, gives 'green')."""
        return 'blue' if self.blue_tiles > self.green_tiles else 'green'
