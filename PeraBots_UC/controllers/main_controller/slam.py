"""Pose estimation and occupancy-grid mapping (wheel encoders + IMU yaw + 5 distance beams).

Pose is the wheel-axle centre in a frame fixed at the robot's pose on the first update
(x forward, y left, theta CCW). The grid stores log-odds per cell in a dict, so it is unbounded.
"""

import math

from config import WHEEL_RADIUS, DS_MAX, GRID_RES, SENSOR_POSES

L_OCC, L_FREE = 0.9, -0.1       # log-odds increments (hits stick, free passes erode slowly)
L_MIN, L_MAX = -2.0, 4.0
OCC_T, FREE_T = 0.5, -0.05      # above OCC_T = occupied, at/below FREE_T = free, else unknown
HIT_MARGIN = 5                  # mm below DS_MAX still counted as a hit
MAX_TILT = 0.15                 # rad, skip mapping while pitched/rolled


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Slam:
    def __init__(self, visit_radius=0.05):
        n = int(visit_radius / GRID_RES)
        self._visit_disc = [(dx, dy) for dx in range(-n, n + 1) for dy in range(-n, n + 1)
                            if math.hypot(dx, dy) * GRID_RES <= visit_radius]    # ground counted as travelled around the axle
        self.x = self.y = self.theta = 0.0
        self.grid = {}
        self.cam = {}                   # camera-seen obstacle cells -> step last seen (soft hints)
        self.visits = set()             # grid cells the robot body has covered (path memory)
        self.inspected = set()          # grid cells whose floor colour the camera has seen (Section 2)
        self._yaw0 = self._wl = self._wr = None

    # ---- update -------------------------------------------------------
    def update(self, r):
        if self._yaw0 is None:
            self._yaw0, self._wl, self._wr = r.yaw, r.left_wheel, r.right_wheel
        theta = wrap(r.yaw - self._yaw0)
        dl = (r.left_wheel - self._wl) * WHEEL_RADIUS
        dr = (r.right_wheel - self._wr) * WHEEL_RADIUS
        self._wl, self._wr = r.left_wheel, r.right_wheel
        d = (dl + dr) / 2
        mid = self.theta + wrap(theta - self.theta) / 2
        self.x += d * math.cos(mid)
        self.y += d * math.sin(mid)
        self.theta = theta
        self._visit()
        if abs(r.roll) < MAX_TILT and abs(r.pitch) < MAX_TILT:
            self._map(r)

    def _map(self, r):
        c, s = math.cos(self.theta), math.sin(self.theta)
        for name, ox, oy, ang in SENSOR_POSES:
            mm = getattr(r, name)
            hit = mm < DS_MAX - HIT_MARGIN
            sx = self.x + ox * c - oy * s
            sy = self.y + ox * s + oy * c
            a = self.theta + ang
            dist = mm / 1000.0 + (0.005 if hit else 0.0)   # land inside the wall cell
            ex, ey = sx + dist * math.cos(a), sy + dist * math.sin(a)
            cells = list(_bresenham(self.cell(sx, sy), self.cell(ex, ey)))
            for cell in cells[:-1]:
                self._add(cell, L_FREE)
                self.cam.pop(cell, None)
            self._add(cells[-1], L_OCC if hit else L_FREE)

    def _visit(self):
        i, j = self.cell(self.x, self.y)
        for dx, dy in self._visit_disc:
            self.visits.add((i + dx, j + dy))

    def _add(self, cell, delta):
        self.grid[cell] = max(L_MIN, min(L_MAX, self.grid.get(cell, 0.0) + delta))

    # ---- queries ------------------------------------------------------
    @staticmethod
    def cell(x, y):
        return int(math.floor(x / GRID_RES)), int(math.floor(y / GRID_RES))

    @staticmethod
    def center(cell):
        return (cell[0] + 0.5) * GRID_RES, (cell[1] + 0.5) * GRID_RES

    def is_occupied(self, cell):
        return self.grid.get(cell, 0.0) > OCC_T

    def is_free(self, cell):
        return self.grid.get(cell, 0.0) <= FREE_T

    def is_unknown(self, cell):
        return not self.is_occupied(cell) and not self.is_free(cell)

    def occupied_cells(self):
        return [c for c, v in self.grid.items() if v > OCC_T]


def _bresenham(a, b):
    (x0, y0), (x1, y1) = a, b
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx, sy = (1 if x1 > x0 else -1), (1 if y1 > y0 else -1)
    err = dx - dy
    while True:
        yield x0, y0
        if (x0, y0) == (x1, y1):
            return
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy
