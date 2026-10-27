"""Frontier exploration on the SLAM occupancy grid: planning, path following, stuck recovery.

Explorer.step(readings) -> (left_speed, right_speed, status), status = 'explore' | 'explored'.
Each section creates its own Explorer (own pose frame and map).
"""

import heapq
import math

import vision
from debug_view import DebugView, encode_image
from config import (CAM_W, CAM_H, AXLE_LENGTH, WHEEL_RADIUS, MAX_SPEED, GRID_RES, ROBOT_RADIUS, NEAR_RADIUS,
                    V_MAX, SENSOR_POSES, DS_MAX)
from slam import Slam, wrap

SQ2 = math.sqrt(2)
NEIGHBOURS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
              (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]
RING = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if (dx, dy) != (0, 0)]


def _disc(radius):
    n = int(math.ceil(radius / GRID_RES))
    return [(dx, dy) for dx in range(-n, n + 1) for dy in range(-n, n + 1)
            if math.hypot(dx, dy) <= radius / GRID_RES]


HARD, NEAR = _disc(ROBOT_RADIUS), _disc(NEAR_RADIUS)

HARD_COST, NEAR_COST, UNKNOWN_COST = 15.0, 2.0, 1.0   # extra multiples of the step length
CAM_COST = 6.0                # cells near camera-seen obstacles (soft: camera range is imprecise)
CAM_TTL = 80                  # control steps a camera obstacle is remembered
FRONTIER_MIN_UNKNOWN = 3      # unknown neighbours (of 8) that make a free cell a frontier
HEADING_WEIGHT = 0.10         # m of path cost per rad of turn needed (prefers going straight on)
GOAL_TOL = 0.08               # m, frontier counts as reached
BLACKLIST_RADIUS = 0.15       # m, around a frontier given up on
DEAD_END_REACH = 7            # cells (0.175 m): walls this close on three sides make a cell part of a dead end
REACHED_RADIUS = 0.06         # m, around a frontier that was reached
REPLAN_STEPS = 8
LOOKAHEAD = 0.12              # m, base pursuit lookahead
PAD_CELLS = 6                 # search margin around the known map

K_TURN = 4.0                  # rad/s per rad of heading error
W_MAX = 3.0                   # rad/s body turn rate limit
TURN_IN_PLACE = 1.0           # rad of heading error above which we stop and rotate
STOP_MM = 70                  # something this close ahead (gap in front of the robot): stop
BRAKE_MM_PER_MS = 900.0       # clear space needed per m/s of speed (beyond STOP_MM): speed <= (ahead-STOP)/this
PATH_HALF = 0.065             # m, half-width of the swept path (robot half-width 0.045 + 2 cm), from the axle line
FRONT_EDGE = 0.026            # m ahead of the axle: front of the robot including its sensors
FORWARD_BEAMS = [p for p in SENSOR_POSES if abs(p[3]) < 1.0]   # the forward fan (not the +-90 degree side beams)
PROXIMITY_MM = 300.0          # steering away from something in the path fades out beyond this gap
SIDE_BASE_MM, SIDE_PER_MS, SIDE_MAX_MM = 50.0, 120.0, 85.0   # side clearance wanted: base + per m/s, capped
K_SIDE = 2.5                  # rad/s of steering away when a side wall is right at the clearance limit
K_DIAG = 2.0                  # rad/s of steering away from an obstacle at a front corner
SPIN_ON, SPIN_OFF = 0.22, 0.08    # rad of heading error that starts / ends an in-place spin
W_MIN = 2.0                   # rad/s, slowest spin (below this the car does not move)
K_STRAIGHT = 1.0              # rad/s per rad of heading error while driving straight
SIDE_MM = 55                  # a side wall closer than this pushes the heading away from it
BIAS_MAX, BIAS_LOOK = 0.2, 0.15
K_CENTRE = 3.0                # rad/s per metre of left/right imbalance between two close walls
K_CENTRE_MAZE = 14.0          # same, Section 2 corridors (23.8 cm wide: a 1 cm offset should be corrected firmly)
CENTRE_MAX_ERR = 0.5          # rad, centring only while the path ahead is roughly straight (not while turning at a junction)
CENTRE_DEADBAND_MM = 3.0      # left/right difference below this is sensor noise
CENTRE_W = 1.2                # rad/s, cap on the centring correction
CENTRE_MAX_MM = 250.0         # both side walls must be closer than this to centre between them
LOOKAHEAD_PER_MS = 0.35       # extra pursuit lookahead (m) per m/s of speed
PURSUIT_HALF_WIDTH = 0.06     # m, clearance checked either side of the line to the pursuit point
STICKY_RADIUS = 0.5           # m around the previous goal that still counts as "the same direction"
STICKY_BONUS = 0.25           # m of score credited to candidates near the previous goal (less goal jumping)
SCAN_MIN_TRAVEL = 0.8         # m driven since the last 360 scan before another is allowed
SPIN_RATE = 2.5               # rad/s of the in-place 360 scan
SPIN_ABORT_SIDE_MM = 45       # a wall this close beside us cancels the spin (the tail swings out)
NOGOAL_DEBOUNCE = 3           # steps without a goal before we start spinning to look around
STUCK_STEPS = 40              # control steps (~2.5 s) with no pose change
STUCK_MOVE = 0.03
RECOVER_STEPS = 24
BACKUP_SPEED = 0.08           # m/s, reversing out of a wedge
SCAN_TURN = 2 * math.pi + 0.5  # rad of in-place scanning before declaring "explored"
TARGET_IGNORE_STEPS = 100     # after getting stuck, ignore the camera target for this long
TARGET_SNAP = 0.15            # m, a target inside a wall is moved to the nearest reachable cell within this
TARGET_REPLAN_DIST = 0.10     # m the target may move before we replan immediately
APPROACH_SPEED = 0.18         # m/s, final straight run onto a camera target
CREEP_LIMIT = 25              # steps of creeping at the target point before giving up on it
REACHED = 0.04                # m, target point reached
CREEP_SPEED = 0.06            # m/s when the path is empty (arrived at the goal cell)
GAIN_WINDOW = 10              # cells (0.25 m) either side when measuring how unknown a frontier's surroundings are
GAIN_CANDIDATES = 40          # frontiers (cheapest first) scored for unknown-ness
UNKNOWN_WEIGHT = 0.6          # m of path cost a fully unknown surrounding is worth (greedy mode)
GOAL_PATIENCE = 30            # steps without getting closer to the goal before we declare it unreachable
MAX_GOAL_SWITCHES = 4         # goals tried in one planning round before giving up for this step
MAX_RELAX = 2                 # how far the frontier test is relaxed on each retry after "explored"


def _unknown_fraction(slam, c):
    """Share of unknown cells in a window around c (sampled every 2nd cell): 0 = all known, 1 = all unknown."""
    n = unknown = 0
    for dx in range(-GAIN_WINDOW, GAIN_WINDOW + 1, 2):
        for dy in range(-GAIN_WINDOW, GAIN_WINDOW + 1, 2):
            n += 1
            unknown += slam.is_unknown((c[0] + dx, c[1] + dy))
    return unknown / n


def plan(slam, keep_goal, blacklist, target=None, revisit_cost=0.0, min_unknown=FRONTIER_MIN_UNKNOWN, inspect=False,
         unknown_weight=0.0, sticky=None, away_weight=0.0, back_x=None):
    """Dijkstra from the robot over the grid. Returns (goal_cell, [cell, ...]) to the best frontier.

    This is a flood fill (wavefront) from the robot over the memory map. Occupied cells are blocked;
    inflated cells are allowed but expensive (never a dead end); unknown cells are traversable at a
    premium (re-planned as the map fills in); cells already driven cost extra (revisit_cost).
    """
    occ = set(slam.occupied_cells())
    hard, near = set(), set()
    for (i, j) in occ:
        for dx, dy in NEAR:
            near.add((i + dx, j + dy))
        for dx, dy in HARD:
            hard.add((i + dx, j + dy))

    camzone = set()
    for (i, j) in slam.cam:
        for dx, dy in HARD:
            camzone.add((i + dx, j + dy))

    start = slam.cell(slam.x, slam.y)
    tcell = slam.cell(*target) if target else None
    xs = [c[0] for c in slam.grid] + [start[0]] + ([tcell[0]] if tcell else [])
    ys = [c[1] for c in slam.grid] + [start[1]] + ([tcell[1]] if tcell else [])
    ilo, ihi = min(xs) - PAD_CELLS, max(xs) + PAD_CELLS
    jlo, jhi = min(ys) - PAD_CELLS, max(ys) + PAD_CELLS

    def blacklisted(c):
        cx, cy = slam.center(c)
        return any(math.hypot(cx - bx, cy - by) < rad for bx, by, rad in blacklist)

    def blocked(c, dx, dy):
        return any((c[0] + dx * k, c[1] + dy * k) in occ for k in range(1, DEAD_END_REACH))

    def dead_end(c):
        return sum(blocked(c, dx, dy) for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))) >= 3

    def is_frontier(c):
        if not slam.is_free(c) or c in hard or c in camzone:
            return False
        if inspect and c not in slam.visits and (inspect > 1 or dead_end(c)):
            return not blacklisted(c)                     # a dead end (or, inspect=2, any floor) never driven over: go and look
        unknown = sum(1 for dx, dy in RING if slam.is_unknown((c[0] + dx, c[1] + dy)))
        return unknown >= min_unknown and not blacklisted(c)

    dist, parent, frontiers = {start: 0.0}, {}, []
    heap = [(0.0, start)]
    while heap:
        d, c = heapq.heappop(heap)
        if d > dist[c]:
            continue
        if c != start and is_frontier(c):
            frontiers.append(c)
        for dx, dy, w in NEIGHBOURS:
            n = (c[0] + dx, c[1] + dy)
            if not (ilo <= n[0] <= ihi and jlo <= n[1] <= jhi) or n in occ or (back_x is not None and slam.center(n)[0] < back_x):
                continue
            extra = HARD_COST if n in hard else NEAR_COST if n in near else 0.0
            if n in camzone and n not in hard:
                extra += CAM_COST
            if revisit_cost and n in slam.visits:
                extra += revisit_cost                     # path memory: prefer ground not yet driven
            if slam.is_unknown(n):
                extra += UNKNOWN_COST
            nd = d + w * (1.0 + extra)
            if nd < dist.get(n, float('inf')):
                dist[n], parent[n] = nd, c
                heapq.heappush(heap, (nd, n))

    if tcell is not None:
        if tcell not in dist or tcell in occ:             # estimate landed in/behind a wall: use the closest reachable cell
            near = [c for c in dist if math.hypot(c[0] - tcell[0], c[1] - tcell[1]) * GRID_RES <= TARGET_SNAP]
            tcell = min(near, key=lambda c: math.hypot(c[0] - tcell[0], c[1] - tcell[1])) if near else None
        if tcell is not None:
            return tcell, _trace(parent, tcell, start)   # camera target (red floor) beats frontiers
    if not frontiers:
        return None, []
    if keep_goal in dist and keep_goal in frontiers:
        goal = keep_goal                      # hysteresis: don't flip-flop between frontiers
    else:
        def base(c):
            cx, cy = slam.center(c)
            turn = abs(wrap(math.atan2(cy - slam.y, cx - slam.x) - slam.theta))
            score = dist[c] * GRID_RES + HEADING_WEIGHT * turn - away_weight * math.hypot(cx, cy)   # origin = start pose
            if sticky and math.hypot(cx - sticky[0], cy - sticky[1]) < STICKY_RADIUS:
                score -= STICKY_BONUS                     # keep heading where we were going
            return score
        if unknown_weight:
            # greedy: pull hard towards frontiers surrounded by the most unexplored space
            shortlist = sorted(frontiers, key=base)[:GAIN_CANDIDATES]
            goal = min(shortlist, key=lambda c: base(c) - unknown_weight * _unknown_fraction(slam, c))
        else:
            goal = min(frontiers, key=base)

    return goal, _trace(parent, goal, start)


def _trace(parent, goal, start):
    path, c = [], goal
    while c != start:
        path.append(c)
        c = parent[c]
    path.reverse()
    return path


class Explorer:
    def __init__(self, name='explorer', camera=None, v_max=V_MAX, v_boost=None, revisit_cost=0.0, retry=False, max_retries=None, inspect=False,
                 greedy=False, scan_at_decisions=False, away=0.0, centre_gain=K_CENTRE, back_x=None, visit_radius=0.05):
        self.name = name
        self.camera = camera          # None, 'floor' (Section 1) or 'maze' (Section 2): see vision.py
        self.v_max = v_max
        self.revisit_cost = revisit_cost   # extra path cost per already-driven grid cell (Section 2)
        self.retry = retry            # when nothing is left to explore, forget given-up frontiers and look again
        self.retries = 0
        self.max_retries = max_retries
        self.centre_gain = centre_gain   # rad/s per metre of left/right imbalance when between two walls
        self.back_x = back_x         # never plan through ground further back than this (start frame x): that is outside the course
        self.away = away   # >0: prefer frontiers far from the start pose, <0: near the start first
        self.greedy = greedy          # Section 1: favour unknown space, abandon goals that make no progress
        self._watch = (None, 0.0, 0)  # goal, best remaining path length (m), step when it last improved
        self.inspect = inspect        # also treat floor the camera has not seen yet as something to explore
        self.approach = False         # owner asks for a straight final run onto self.target
        self.approach_failed = False
        self._creep = 0
        self._spinning = False
        self.scan_at_decisions = scan_at_decisions   # Section 1: spin 360 degrees when picking a new goal
        self._spin_left = 0.0
        self._spin_prev = 0.0
        self._spin_dir = 1.0
        self._last_scan_xy = (0.0, 0.0)
        self._last_goal_xy = None
        self._nogoal = 0
        self.flags = []               # [(x, y, kind)] things the owner wants drawn in the viewer
        self.v_boost = v_boost or v_max   # speed while driving to a camera target
        self.tiles_seen = []          # [(x, y, d, colour)] blue/green tile pixels seen this step
        self.red_points = []          # [(x, y, d)] red floor seen this step
        self.cam_marks = []           # [(u, v, kind)] detections in image pixels
        self.cmd = (0.0, 0.0)
        self.target = None            # (x, y) the owner wants us to drive to instead of exploring
        self.target_ignore = 0
        self._planned_target = None
        self.info = {}                # free-form key/values the owner wants shown in the viewer
        self.debug = DebugView()
        self.status = 'explore'
        self.slam = Slam(visit_radius)
        self.goal = None
        self.path = []
        self.blacklist = []           # world (x, y) of frontiers reached or given up on
        self.steps = 0
        self.scan_total = 0.0
        self.explored = False
        self.recover_left = 0
        self.recover_dir = 1
        self._prev_theta = 0.0
        self._ref = (0.0, 0.0, 0.0, 0)  # x, y, theta, step of the last "made progress" point

    def step(self, r):
        left, right, self.status = self._step(r)
        self.cmd = (left, right)
        if self.debug.log_due():
            self.debug.log(self._log_line(r))
        if self.debug.due():
            self.debug.publish(self._snapshot(r))
        return left, right, self.status

    def _log_line(self, r):
        s, f = self.slam, lambda v: '%.2f' % v
        cell = lambda c: '(%.2f,%.2f)' % s.center(c) if c else '-'
        tgt = '(%.2f,%.2f)' % tuple(self.target) if self.target else '-'
        info = ' '.join('%s=%s' % kv for kv in self.info.items())
        return ('[%s #%d] %s%s | pose x=%.3f y=%.3f th=%.1fdeg | ds F=%.0f FL=%.0f L=%.0f FR=%.0f R=%.0f L15=%.0f R15=%.0f L30=%.0f R30=%.0f mm | '
                'rgb=%s yaw=%.1fdeg wheels=(%.2f,%.2f) | goal=%s target=%s path=%d blacklist=%d '
                'cam_cells=%d red_pts=%d grid=%d occ=%d scan=%.1f | cmd L=%s R=%s | %s' % (
                    self.name, self.steps, self.status, ' RECOVER' if self.recover_left > 0 else '',
                    s.x, s.y, math.degrees(s.theta), r.front, r.front_left, r.left, r.front_right, r.right,
                    r.front_l15, r.front_r15, r.front_l30, r.front_r30,
                    r.floor_rgb, math.degrees(r.yaw), r.left_wheel, r.right_wheel,
                    cell(self.goal), tgt, len(self.path), len(self.blacklist),
                    len(s.cam), len(self.red_points), len(s.grid), len(s.occupied_cells()),
                    self.scan_total, f(self.cmd[0]), f(self.cmd[1]), info))

    def _snapshot(self, r):
        s = self.slam
        cell = lambda c: [round(v, 3) for v in s.center(c)]
        return {
            'name': self.name, 'res': GRID_RES, 'status': self.status, 'steps': self.steps,
            'recovering': self.recover_left > 0, 'info': self.info,
            'pose': [s.x, s.y, s.theta],
            'occ': [list(c) for c, v in s.grid.items() if s.is_occupied(c)],
            'free': [list(c) for c in s.grid if s.is_free(c)],
            'path': [cell(c) for c in self.path],
            'goal': cell(self.goal) if self.goal else None,
            'blacklist': [list(b[:2]) for b in self.blacklist],
            'target': list(self.target) if self.target else None,
            'red_floor': [[p[0], p[1]] for p in self.red_points],
            'cam_obstacles': [cell(c) for c in s.cam],
            'camera': {'w': CAM_W, 'h': CAM_H, 'ppm': encode_image(r.camera_image, CAM_W, CAM_H),
                       'marks': self.cam_marks, 'col_step': vision.COL_STEP, 'row_min': vision.ROW_MIN,
                       'horizon': vision.CY} if self.camera and r.camera_image else None,
            'cmd': list(self.cmd),
            'flags': [list(f) for f in self.flags],
            'visits': [list(c) for c in s.visits] if self.revisit_cost else [],
        }

    def _step(self, r):
        s = self.slam
        s.update(r)
        self.steps += 1
        if self.camera:
            self._see(r)
        if self.steps == 1:
            self._ref = (s.x, s.y, s.theta, 0)

        if self.recover_left > 0:
            self.recover_left -= 1
            return (*self._recover_cmd(), 'explore')

        target = self.target if self.steps >= self.target_ignore else None
        if self.approach and target is not None and self._line_clear(target):
            if self._stuck(r):
                return (*self._recover_cmd(), 'explore')
            return (*self._approach(r, target), 'explore')
        moved = (target is None) != (self._planned_target is None) or (
            target and self._planned_target and
            math.hypot(target[0] - self._planned_target[0], target[1] - self._planned_target[1]) > TARGET_REPLAN_DIST)
        if self.steps % REPLAN_STEPS == 1 or not self.path or moved:
            self._replan(target)

        if self._spin_left > 0:
            cmd = self._spin(r, target)
            if cmd:
                return (*cmd, 'explore')

        if self.goal is None:
            self._nogoal += 1
            if self._nogoal <= NOGOAL_DEBOUNCE:          # probably just between frontiers: keep rolling
                return (*self._wheels(min(CREEP_SPEED, self._speed_cap(r)), 0.0), 'explore')
            cmd = self._scan()
            return (*cmd, 'explored' if self.explored else 'explore')

        self._nogoal = 0
        self.scan_total, self.explored = 0.0, False
        if self._stuck(r):
            return (*self._recover_cmd(), 'explore')
        return (*self._follow(r), 'explore')

    # ---- planning -----------------------------------------------------
    def _see(self, r):
        s = self.slam
        obstacles, cleared, red, self.cam_marks, self.tiles_seen = vision.process(
            r.camera_image, s.x, s.y, s.theta, self.camera)
        for p in cleared:
            if self.camera == 'maze':
                s.inspected.add(s.cell(*p))
            else:
                s.cam.pop(s.cell(*p), None)
        for p in obstacles:
            s.cam[s.cell(*p)] = self.steps
        if self.steps % 10 == 0:
            for c in [c for c, t in s.cam.items() if self.steps - t > CAM_TTL]:
                del s.cam[c]
        self.red_points = red

    def _replan(self, target):
        s = self.slam
        self._planned_target = target
        prev_goal = self.goal
        if self.goal is not None and target is None:
            gx, gy = s.center(self.goal)
            if math.hypot(gx - s.x, gy - s.y) < GOAL_TOL:
                self.blacklist.append((gx, gy, REACHED_RADIUS))     # small: floor next to it may still be unseen
                self.goal = None
        for _ in range(MAX_GOAL_SWITCHES):
            self._plan_once(target)
            if not self.greedy or not self._unreachable():
                break
            if self.target is None and self.goal is not None:   # no progress: give this goal up, take the next best
                self.blacklist.append(s.center(self.goal) + (BLACKLIST_RADIUS,))
            self.goal, self.path, self._watch = None, [], (None, 0.0, self.steps)
        self._maybe_start_spin(prev_goal, target)

    def _maybe_start_spin(self, prev_goal, target):
        """A new goal was just chosen: at a decision point look all the way round first."""
        s = self.slam
        if (not self.scan_at_decisions or target is not None or self.goal is None or self.goal == prev_goal
                or self._spin_left > 0):
            return
        if math.hypot(s.x - self._last_scan_xy[0], s.y - self._last_scan_xy[1]) < SCAN_MIN_TRAVEL:
            return
        self._spin_left, self._spin_prev, self._last_scan_xy = 2 * math.pi, s.theta, (s.x, s.y)

    def _plan_once(self, target):
        s = self.slam
        self.goal, self.path = plan(s, self.goal, self.blacklist, target, self.revisit_cost,
                                    FRONTIER_MIN_UNKNOWN - min(self.retries, MAX_RELAX), self.inspect,
                                    UNKNOWN_WEIGHT if self.greedy else 0.0, self._last_goal_xy,
                                    self.away, self.back_x)
        if self.goal is not None:
            self._last_goal_xy = s.center(self.goal)

    def _spin(self, r, target):
        """One in-place turn (360 degrees) so the camera and beams see everything around us.

        Returns the wheel command, or None when the spin is over/cancelled (red appeared, wall too close).
        """
        s = self.slam
        if target is not None or min(r.left, r.right) < SPIN_ABORT_SIDE_MM or self._ahead_mm(r) < STOP_MM:
            self._spin_left = 0.0
            self._ref = (s.x, s.y, s.theta, self.steps)
            return None
        if self._spin_left == 2 * math.pi:               # first step of this spin: pick the open side
            self._spin_dir = 1.0 if (r.left + r.front_left) >= (r.right + r.front_right) else -1.0
        self._spin_left -= abs(wrap(s.theta - self._spin_prev))
        self._spin_prev = s.theta
        self._ref = (s.x, s.y, s.theta, self.steps)      # turning in place is progress, not "stuck"
        if self._spin_left <= 0.0:
            self._spin_left = 0.0
            return None
        return self._wheels(0.0, self._spin_dir * SPIN_RATE)

    def _recover_cmd(self):
        """Wedged against something: back straight off first (turning would swing the tail into it), then turn away."""
        if self.recover_left > RECOVER_STEPS // 2:
            return self._wheels(-BACKUP_SPEED, 0.0)
        return self._wheels(0.0, self.recover_dir * 2.0)

    def _unreachable(self):
        """True when the current goal has not got closer for GOAL_PATIENCE steps (blocked, oscillating...)."""
        if self.goal is None:
            return False
        goal, best, since = self._watch
        remaining = len(self.path) * GRID_RES
        if goal != self.goal or remaining < best - 0.03:
            self._watch = (self.goal, remaining, self.steps)
            return False
        return self.steps - since > GOAL_PATIENCE

    def _scan(self):
        """No frontier known: rotate in place to look around; give up after a full turn."""
        s = self.slam
        self.scan_total += abs(wrap(s.theta - self._prev_theta))
        self._prev_theta = s.theta
        if self.scan_total >= SCAN_TURN:
            given_up = [b for b in self.blacklist if b[2] == BLACKLIST_RADIUS]
            if self.retry and (given_up or self.max_retries is None) and (self.max_retries is None or self.retries < self.max_retries):
                self.retries += 1                         # look again at the frontiers given up on
                self.blacklist = [b for b in self.blacklist if b[2] != BLACKLIST_RADIUS]
                self.scan_total = 0.0
                self.goal, self.path = None, []
                self._replan(None)
                return self._wheels(0.0, 2.0)
            self.explored = True
            return 0.0, 0.0
        return self._wheels(0.0, 2.0)

    # ---- stuck handling -----------------------------------------------
    def _stuck(self, r):
        s = self.slam
        rx, ry, rth, rstep = self._ref
        moved = math.hypot(s.x - rx, s.y - ry) + 0.1 * abs(wrap(s.theta - rth))
        if moved > STUCK_MOVE:
            self._ref = (s.x, s.y, s.theta, self.steps)
            return False
        if self.steps - rstep < STUCK_STEPS:
            return False
        if self.target is not None:
            self.target_ignore = self.steps + TARGET_IGNORE_STEPS
        elif self.goal is not None:                   # give up on this frontier
            self.blacklist.append(s.center(self.goal) + (BLACKLIST_RADIUS,))
        self.goal, self.path = None, []
        self.recover_dir = 1 if (r.left + r.front_left) >= (r.right + r.front_right) else -1
        self.recover_left = RECOVER_STEPS
        self._ref = (s.x, s.y, s.theta, self.steps)
        return True

    # ---- final approach -----------------------------------------------
    def _line_clear(self, target):
        """No mapped obstacle on the straight line to the target (so a direct run is safe)."""
        s = self.slam
        dx, dy = target[0] - s.x, target[1] - s.y
        n = int(math.hypot(dx, dy) / 0.02) + 1
        for k in range(n + 1):
            c = s.cell(s.x + dx * k / n, s.y + dy * k / n)
            if s.is_occupied(c) or c in s.cam:
                return False
        return True

    def _approach(self, r, target):
        """Drive straight at the target, braking and steering for anything inside the swept path.

        Uses the same swept-path test as normal driving, so doorway walls beside the path don't stall
        us but a wall or cube at an angle in front does.
        """
        s = self.slam
        dx, dy = target[0] - s.x, target[1] - s.y
        if math.hypot(dx, dy) < REACHED:                  # at the point but not on it yet: creep on
            self._creep += 1
            if self._creep > CREEP_LIMIT:
                self.approach_failed, self.approach = True, False
                self.target_ignore, self._creep = self.steps + 60, 0
            err, v = 0.0, CREEP_SPEED
        else:
            self._creep = 0
            err = wrap(math.atan2(dy, dx) - s.theta)
            v = APPROACH_SPEED
        return self._aim(r, err, v)

    # ---- path following -----------------------------------------------
    @staticmethod
    def _hits_ahead(r):
        """[(gap_mm, lateral_m)] for every forward beam whose hit point lies inside the swept path.

        The hit point is computed from the beam's mounting pose and reading, so it works for any beam
        in the fan. Walls alongside us (lateral offset beyond PATH_HALF) are not "ahead".
        gap_mm is the free distance between the front of the robot and that point.
        """
        hits = []
        for name, ox, oy, ang in FORWARD_BEAMS:
            d = getattr(r, name)
            if d >= DS_MAX - 5:
                continue
            px = ox + d / 1000.0 * math.cos(ang)
            py = oy + d / 1000.0 * math.sin(ang)
            if px > 0.0 and abs(py) < PATH_HALF:
                hits.append(((px - FRONT_EDGE) * 1000.0, py))
        return hits

    @classmethod
    def _ahead_mm(cls, r):
        """Free distance (mm) to the nearest thing inside the swept path (DS_MAX if nothing)."""
        return min([gap for gap, _ in cls._hits_ahead(r)] + [DS_MAX])

    @classmethod
    def _steer_away(cls, r):
        """Turn rate (rad/s, +ve = left) that steers away from things in the swept path, stronger when closer."""
        left = right = 0.0
        for gap, py in cls._hits_ahead(r):
            prox = max(0.0, 1.0 - max(gap, 0.0) / PROXIMITY_MM)
            push = prox * (PATH_HALF - abs(py)) / PATH_HALF
            if py > 0.005:
                left = max(left, push)
            elif py < -0.005:
                right = max(right, push)
        return K_DIAG * (right - left)

    def _speed_cap(self, r):
        """Fastest speed (m/s) from which we can still stop before what is ahead."""
        return max(0.0, (self._ahead_mm(r) - STOP_MM) / BRAKE_MM_PER_MS)

    def _segment_free(self, x0, y0, x1, y1):
        """No mapped obstacle on the segment, nor within PURSUIT_HALF_WIDTH either side of it."""
        s = self.slam
        dx, dy = x1 - x0, y1 - y0
        length = math.hypot(dx, dy)
        if length < 1e-6:
            return True
        nx, ny = -dy / length, dx / length
        for k in range(int(length / GRID_RES) + 1):
            t = min(1.0, k * GRID_RES / length)
            for off in (-PURSUIT_HALF_WIDTH, 0.0, PURSUIT_HALF_WIDTH):
                if s.is_occupied(s.cell(x0 + dx * t + nx * off, y0 + dy * t + ny * off)):
                    return False
        return True

    def _pursuit_point(self, vmax):
        """Farthest path waypoint within the (speed-scaled) lookahead that we can drive to in a straight line."""
        s = self.slam
        if not self.path:                             # arrived at the goal cell: keep creeping straight on
            return s.x + 0.15 * math.cos(s.theta), s.y + 0.15 * math.sin(s.theta)
        look = LOOKAHEAD + LOOKAHEAD_PER_MS * vmax
        within = [s.center(c) for c in self.path if math.hypot(s.center(c)[0] - s.x, s.center(c)[1] - s.y) <= look]
        for p in reversed(within):
            if self._segment_free(s.x, s.y, p[0], p[1]):
                return p
        return s.center(self.path[0])

    def _follow(self, r):
        s = self.slam
        vmax = self.v_boost if self.target is not None and self.steps >= self.target_ignore else self.v_max
        if not self.path:
            vmax = min(vmax, CREEP_SPEED)
        tx, ty = self._pursuit_point(vmax)
        return self._aim(r, wrap(math.atan2(ty - s.y, tx - s.x) - s.theta), vmax)

    def _aim(self, r, err, vmax, cap=True):
        """The car barely turns on arcs but spins reliably in place: spin when badly aimed, else go straight."""
        if abs(err) > SPIN_ON or (self._spinning and abs(err) > SPIN_OFF):
            self._spinning = True
            w = max(-W_MAX, min(W_MAX, K_TURN * err))
            return self._wheels(0.0, math.copysign(max(abs(w), W_MIN), err))
        self._spinning = False
        if cap and self._ahead_mm(r) < STOP_MM:           # about to touch: turn to the open side
            return self._wheels(0.0, 1.5 if (r.left + r.front_left) >= (r.right + r.front_right) else -1.5)
        return self._wheels(min(vmax, self._speed_cap(r)) if cap else vmax, K_STRAIGHT * err)

    @staticmethod
    def _wheels(v, w):
        """Body speed (m/s, rad/s) -> wheel speeds (rad/s)."""
        left = (v - w * AXLE_LENGTH / 2) / WHEEL_RADIUS
        right = (v + w * AXLE_LENGTH / 2) / WHEEL_RADIUS
        k = max(abs(left), abs(right)) / MAX_SPEED
        if k > 1.0:                                   # keep the turning ratio when a wheel would saturate
            left, right = left / k, right / k
        return left, right
