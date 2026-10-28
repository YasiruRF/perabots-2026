"""Run telemetry: status lines in the Webots console and the optional live status window (gui.py).

Console output (every PRINT_PERIOD s of simulation time, plus one line per event):
    [  12.3 s] section = 1 | speed = 0.19 m/s | red_tile = 1
    [  61.0 s] section = 2 | speed = 0.17 m/s | red_tile = 2 | blue_tile = 1 | green_tile = 2

The red markers are counted in the order the run meets them: 1 = start zone, 2 = transition zone /
Section 2 entrance, 3 = maze end cell (the run ends there).

The window is display-only: it never sends anything back to the robot (rulebook 4.4, no external
commands). It runs as a separate process fed over a pipe, so a missing tkinter, no display or a
closed window can never stall or crash the controller.
"""

import importlib.util
import json
import math
import os
import subprocess
import sys
import threading

from config import GUI_ENABLED, PRINT_PERIOD, WHEEL_RADIUS

GUI_PERIOD = 0.2            # s of simulation time between window updates
SPEED_SMOOTH = 0.3          # low-pass weight of the newest speed sample


class Telemetry:
    def __init__(self):
        self.section = None
        self.red_tiles = 0
        self.blue_tiles = self.green_tiles = 0
        self.tiles = []             # [(time, colour, x, y)] every tile recorded, in order
        self.speed = 0.0            # m/s, smoothed, from the wheel encoders
        self.distance = 0.0         # m travelled (encoder path length)
        self.majority = None
        self.done = False
        self._t = self._wheels = None
        self._next_print = self._next_gui = 0.0
        self._gui = _GuiLink() if GUI_ENABLED else None

    # ---- inputs -----------------------------------------------------------
    def update(self, t, r, pose=None):
        """Call every control step with the sim time, hardware.Readings and the (x, y) odometry pose."""
        wheels = (r.left_wheel, r.right_wheel)
        if self._wheels is not None and t > self._t and not any(map(math.isnan, wheels)):
            d = abs((wheels[0] - self._wheels[0]) + (wheels[1] - self._wheels[1])) / 2 * WHEEL_RADIUS
            self.distance += d
            self.speed += SPEED_SMOOTH * (d / (t - self._t) - self.speed)
        self._t, self._wheels = t, wheels
        if self.done:
            self.speed = 0.0
        if t >= self._next_print and self.section is not None:
            self._next_print = t + PRINT_PERIOD
            self._out(self._status_line(t))
        if self._gui and t >= self._next_gui:
            self._next_gui = t + GUI_PERIOD
            self._gui.state(self._snapshot(t, pose))

    def start(self, t, section):
        self.section = section
        if section == 1:
            self.red_tiles = 1
            self._event(t, 'START on the start zone (red_tile = 1) -> Section 1: obstacle navigation')
        else:
            self.red_tiles = 2
            self._event(t, 'START at the Section 2 entrance (red_tile = 2) -> Section 2: maze exploration')

    def enter_section2(self, t):
        self.section, self.red_tiles = 2, 2
        self._event(t, f'red_tile = 2: transition zone reached in {t:.1f} s, {self.distance:.2f} m '
                       f'-> Section 2: maze exploration')

    def tile(self, t, color, x, y):
        """A blue/green tile counted by the floor sensor (x, y: odometry position in the maze frame)."""
        self.tiles.append((t, color, x, y))
        if color == 'blue':
            self.blue_tiles += 1
        else:
            self.green_tiles += 1
        self._event(t, f'{color.upper()} tile #{len(self.tiles)} recorded at ({x:+.2f}, {y:+.2f}) m '
                       f'-> blue_tile = {self.blue_tiles} | green_tile = {self.green_tiles}')

    def finish(self, t, majority):
        self.red_tiles, self.majority, self.done, self.speed = 3, majority, True, 0.0
        self._event(t, 'red_tile = 3: end cell reached -> STOP')
        self._event(t, f'led_{majority} ON (majority colour = {majority})')
        lines = ['=' * 64,
                 f'RUN COMPLETE at {t:.1f} s, distance travelled {self.distance:.2f} m',
                 f'  red_tile   = {self.red_tiles}',
                 f'  blue_tile  = {self.blue_tiles}',
                 f'  green_tile = {self.green_tiles}',
                 f'  majority   = {majority.upper()}  (led_{majority} on)']
        lines += [f'  tile {i}: {c:<5} at {tt:6.1f} s, ({x:+.2f}, {y:+.2f}) m'
                  for i, (tt, c, x, y) in enumerate(self.tiles, 1)]
        lines.append('=' * 64)
        for line in lines:
            self._out(line)

    # ---- output -----------------------------------------------------------
    def _status_line(self, t):
        line = f'[{t:6.1f} s] section = {self.section} | speed = {self.speed:.2f} m/s | red_tile = {self.red_tiles}'
        if self.section == 2:
            line += f' | blue_tile = {self.blue_tiles} | green_tile = {self.green_tiles}'
        return line

    def _event(self, t, text):
        self._out(f'[{t:6.1f} s] >>> {text}')
        if self._gui:
            self._gui.event(f'{t:6.1f} s  {text}')

    @staticmethod
    def _out(line):
        print(line, flush=True)

    def _snapshot(self, t, pose):
        return {'t': round(t, 2), 'section': self.section, 'speed': round(self.speed, 3),
                'distance': round(self.distance, 3), 'red': self.red_tiles, 'blue': self.blue_tiles,
                'green': self.green_tiles, 'majority': self.majority, 'done': self.done,
                'pose': [round(pose[0], 3), round(pose[1], 3)] if pose else None,
                'tiles': [[c, round(x, 3), round(y, 3)] for _, c, x, y in self.tiles]}


class _GuiLink:
    """Starts gui.py and feeds it JSON lines from a background thread (the control loop never waits on it).

    Only the newest state is kept; events are queued. When this controller exits, the pipe closes and
    the window closes with it.
    """

    def __init__(self):
        self._cv = threading.Condition()
        self._state, self._events, self._alive = None, [], False
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gui.py')
        if not sys.executable or not os.path.isfile(script):
            return
        if importlib.util.find_spec('tkinter') is None:    # e.g. the Webots snap's bundled Python
            print(f'live status window off: no tkinter in {sys.executable} (console output only)', flush=True)
            return
        try:
            self._proc = subprocess.Popen([sys.executable, script], stdin=subprocess.PIPE,
                                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception:
            return
        self._alive = True
        threading.Thread(target=self._writer, daemon=True).start()

    def state(self, data):
        with self._cv:
            if self._alive:
                self._state = data
                self._cv.notify()

    def event(self, text):
        with self._cv:
            if self._alive:
                self._events.append(text)
                self._cv.notify()

    def _writer(self):
        pipe = self._proc.stdin
        while True:
            with self._cv:
                while self._state is None and not self._events:
                    self._cv.wait()
                msgs = [{'event': e} for e in self._events]
                if self._state is not None:
                    msgs.append({'state': self._state})
                self._state, self._events = None, []
            try:
                pipe.write(''.join(json.dumps(m) + '\n' for m in msgs).encode())
                pipe.flush()
            except Exception:             # window closed / no tkinter: carry on without it
                with self._cv:
                    self._alive = False
                return
