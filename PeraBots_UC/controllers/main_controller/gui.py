"""Live status window, started by telemetry.py when the controller starts (display only).

Panels:
  run status   section, speed, time, distance, red/blue/green tile counts, majority LED, event log
  SLAM         occupancy grid built from the 9 distance beams (slam.py), the beams themselves, the
               frontier goal and planned path (navigator.py), and what the forward camera detected
  camera       forward camera: raw image, and the same image as vision.py classifies it, with the
               per-column detections it returns (obstacle bases, red floor, blue/green tiles)
  colour       downward colour sensor: averaged RGB and the floor colour perception.py makes of it
  beams        the 9 distance-sensor readings

The camera processing is re-run here on the received image with the controller's own vision.py, so it
shows exactly what the controller computed without costing the control loop anything.

Reads JSON lines on stdin: {"state": {...}} snapshots and {"event": "text"} log lines. It sends nothing
back: the robot stays fully autonomous. Closes when the controller exits (stdin reaches EOF). Exits
quietly if tkinter or a display is not available - the run is not affected either way.
"""

import base64
import json
import math
import queue
import sys
import threading

try:
    import tkinter as tk
except Exception:
    sys.exit(0)

import perception
import vision
from config import CAM_FOV, CAM_H, CAM_W, DS_MAX, GRID_RES, SENSOR_POSES

BG, PANEL, FG, DIM = '#1e1f24', '#2a2c33', '#e8e8ea', '#8c8f99'
RED, BLUE, GREEN, ORANGE, CYAN, MAGENTA = '#e5484d', '#3e7bfa', '#2fb35a', '#f0a030', '#35c4d8', '#d65bd6'
LED_OFF = '#3a3c44'
FONT = 'Helvetica'
MAP_W, MAP_H = 620, 470
CAM_ZOOM = 2
GRID_RGB = {'.': (42, 44, 52), 'f': (86, 90, 102), 'v': (122, 104, 64), '#': (238, 238, 242), 'c': (196, 92, 58)}
STOP_MM = 70            # navigator.STOP_MM: closer than this the robot stops


def _ppm(w, h, rgb):
    return tk.PhotoImage(data=b'P6 %d %d 255\n' % (w, h) + bytes(rgb), format='PPM')


def _hex(rgb):
    return '#%02x%02x%02x' % tuple(max(0, min(255, int(c))) for c in rgb)


class StatusWindow:
    def __init__(self, root):
        self.root, self.msgs = root, queue.Queue()
        self._imgs = {}                        # PhotoImages must stay referenced
        root.title('PeraBots 2026 - main_controller live status')
        root.configure(bg=BG)
        root.resizable(False, False)

        tk.Label(root, text='PeraBots 2026  |  University Category - Phase 1', bg=BG, fg=FG,
                 font=(FONT, 14, 'bold')).grid(row=0, column=0, columnspan=3, sticky='w', padx=12, pady=(10, 0))
        self.phase = tk.Label(root, text='waiting for the simulation...', bg=BG, fg=DIM, font=(FONT, 11))
        self.phase.grid(row=1, column=0, columnspan=3, sticky='w', padx=12, pady=(0, 6))

        left, mid, right = (tk.Frame(root, bg=BG) for _ in range(3))
        left.grid(row=2, column=0, sticky='n', padx=(12, 6), pady=(0, 12))
        mid.grid(row=2, column=1, sticky='n', padx=6, pady=(0, 12))
        right.grid(row=2, column=2, sticky='n', padx=(6, 12), pady=(0, 12))
        self._build_status(left)
        self._build_map(mid)
        self._build_sensors(right)

        threading.Thread(target=self._read, daemon=True).start()
        root.after(100, self._poll)

    # ---- layout -----------------------------------------------------------
    @staticmethod
    def _title(parent, text):
        tk.Label(parent, text=text, bg=BG, fg=DIM, font=(FONT, 9, 'bold')).pack(anchor='w', pady=(6, 2))

    def _build_status(self, f):
        tiles = tk.Frame(f, bg=BG)
        tiles.pack()
        self.val = {}
        items = (('section', 'MAZE SECTION', FG), ('speed', 'SPEED', FG), ('time', 'SIM TIME', FG),
                 ('distance', 'DISTANCE', FG), ('red', 'red_tile', RED), ('blue', 'blue_tile', BLUE),
                 ('green', 'green_tile', GREEN))
        for k, (key, label, colour) in enumerate(items):
            cell = tk.Frame(tiles, bg=PANEL, width=124, height=64)
            cell.grid(row=k // 2, column=k % 2, padx=3, pady=3)
            cell.pack_propagate(False)
            tk.Label(cell, text=label, bg=PANEL, fg=DIM, font=(FONT, 9, 'bold')).pack(pady=(6, 0))
            self.val[key] = tk.Label(cell, text='-', bg=PANEL, fg=colour, font=(FONT, 17, 'bold'))
            self.val[key].pack()
        leds = tk.Frame(tiles, bg=PANEL, width=124, height=64)
        leds.grid(row=3, column=1, padx=3, pady=3)
        leds.pack_propagate(False)
        tk.Label(leds, text='MAJORITY LED', bg=PANEL, fg=DIM, font=(FONT, 9, 'bold')).pack(pady=(6, 2))
        row = tk.Frame(leds, bg=PANEL)
        row.pack()
        self.led = {}
        for name in ('blue', 'green'):
            c = tk.Canvas(row, width=26, height=26, bg=PANEL, highlightthickness=0)
            c.pack(side='left', padx=8)
            self.led[name] = (c, c.create_oval(2, 2, 24, 24, fill=LED_OFF, outline=''))

        self._title(f, 'Events')
        self.log = tk.Text(f, width=36, height=16, bg=PANEL, fg=FG, relief='flat', highlightthickness=0,
                           font=('Courier', 8), state='disabled', wrap='word')
        self.log.pack()

    def _build_map(self, f):
        self.map_title = tk.Label(f, text='SLAM - occupancy grid from the distance beams', bg=BG, fg=DIM,
                                  font=(FONT, 9, 'bold'))
        self.map_title.pack(anchor='w', pady=(6, 2))
        self.map = tk.Canvas(f, width=MAP_W, height=MAP_H, bg=PANEL, highlightthickness=0)
        self.map.pack()
        legend = tk.Canvas(f, width=MAP_W, height=38, bg=BG, highlightthickness=0)
        legend.pack()
        x = 4
        for colour, text in ((GRID_RGB['#'], 'wall (beam hit)'), (GRID_RGB['f'], 'free'),
                             (GRID_RGB['v'], 'driven over'), (GRID_RGB['.'], 'unknown'),
                             (GRID_RGB['c'], 'camera obstacle')):
            legend.create_rectangle(x, 4, x + 10, 14, fill=_hex(colour), outline=DIM)
            x = legend.bbox(legend.create_text(x + 14, 9, text=text, fill=DIM, anchor='w', font=(FONT, 8)))[2] + 12
        x = 4
        for colour, text in ((RED, 'beam hit'), (DIM, 'beam (no hit)'), (CYAN, 'planned path'),
                             (MAGENTA, 'frontier goal / target'), (ORANGE, 'camera: obstacle'),
                             ('#ff6060', 'camera: red floor')):
            legend.create_line(x, 29, x + 12, 29, fill=colour, width=3)
            x = legend.bbox(legend.create_text(x + 16, 29, text=text, fill=DIM, anchor='w', font=(FONT, 8)))[2] + 12

    def _build_sensors(self, f):
        self._title(f, 'Forward camera (100 x 100): raw  |  processed by vision.py')
        row = tk.Frame(f, bg=BG)
        row.pack()
        size = (CAM_W * CAM_ZOOM, CAM_H * CAM_ZOOM)
        self.cam_raw = tk.Canvas(row, width=size[0], height=size[1], bg=PANEL, highlightthickness=0)
        self.cam_raw.pack(side='left', padx=(0, 6))
        self.cam_proc = tk.Canvas(row, width=size[0], height=size[1], bg=PANEL, highlightthickness=0)
        self.cam_proc.pack(side='left')
        self.cam_note = tk.Label(f, text='', bg=BG, fg=DIM, font=(FONT, 8), justify='left', wraplength=410)
        self.cam_note.pack(anchor='w', pady=(2, 0))

        self._title(f, 'Colour sensor (downward, 4 x 4 px averaged)')
        row = tk.Frame(f, bg=PANEL)
        row.pack(fill='x')
        self.swatch = tk.Canvas(row, width=46, height=46, bg=PANEL, highlightthickness=0)
        self.swatch.pack(side='left', padx=8, pady=6)
        self.swatch_rect = self.swatch.create_rectangle(2, 2, 44, 44, fill=PANEL, outline=DIM)
        self.colour_txt = tk.Label(row, text='-', bg=PANEL, fg=FG, font=(FONT, 11, 'bold'), justify='left')
        self.colour_txt.pack(side='left', anchor='w')

        self._title(f, 'Distance beams (mm, 0-500)')
        self.bars = tk.Canvas(f, width=410, height=14 * len(SENSOR_POSES) + 4, bg=PANEL, highlightthickness=0)
        self.bars.pack()

    # ---- input ------------------------------------------------------------
    def _read(self):
        for line in sys.stdin:
            try:
                self.msgs.put(json.loads(line))
            except ValueError:
                pass
        self.msgs.put(None)                   # controller gone

    def _poll(self):
        latest = None
        try:
            while True:
                m = self.msgs.get_nowait()
                if m is None:
                    self.root.destroy()
                    return
                if 'event' in m:
                    self._log(m['event'])
                if 'state' in m:
                    latest = m['state']       # only draw the newest snapshot
        except queue.Empty:
            pass
        if latest:
            self._show(latest)
        self.root.after(80, self._poll)

    # ---- output -----------------------------------------------------------
    def _log(self, text):
        self.log.configure(state='normal')
        self.log.insert('end', text + '\n')
        self.log.see('end')
        self.log.configure(state='disabled')

    def _show(self, s):
        sec = s['section']
        self.val['section'].configure(text=str(sec) if sec else '-')
        self.val['speed'].configure(text=f"{s['speed']:.2f} m/s")
        self.val['time'].configure(text=f"{s['t']:.1f} s")
        self.val['distance'].configure(text=f"{s['distance']:.2f} m")
        self.val['red'].configure(text=str(s['red']))
        self.val['blue'].configure(text=str(s['blue']) if sec == 2 else '-')
        self.val['green'].configure(text=str(s['green']) if sec == 2 else '-')
        if s['done']:
            self.phase.configure(text=f"STOP - stopped at the centre of the end cell (red_tile 3), led_{s['majority']} on",
                                 fg=GREEN)
        elif sec == 1:
            self.phase.configure(text='Section 1 - obstacle navigation to the transition zone', fg=FG)
        elif sec == 2:
            self.phase.configure(text='Section 2 - exploring the maze, counting blue / green tiles', fg=FG)
        for name, (c, oval) in self.led.items():
            c.itemconfigure(oval, fill=(BLUE if name == 'blue' else GREEN) if s['majority'] == name else LED_OFF)

        img = base64.b64decode(s['img']) if s.get('img') else None
        mode = s.get('mode')
        det = vision.process(img, 0.0, 0.0, 0.0, mode) if img and mode else ([], [], [], [])
        self._draw_camera(img, mode, det)
        self._draw_map(s, det)
        self._draw_colour(s['rgb'])
        self._draw_bars(s['ds'])

    # ---- SLAM map ---------------------------------------------------------
    def _draw_map(self, s, det):
        m = self.map
        m.delete('all')
        g, pose = s.get('grid'), s.get('pose')
        self.map_title.configure(text=f"SLAM - Section {s['section']} occupancy grid ({GRID_RES * 100:.1f} cm cells) "
                                      f"from the distance beams, origin = where the section started")
        if not g or not pose:
            return
        rows = g['rows']
        h, w = len(rows), len(rows[0])
        k = max(1, min(MAP_W // w, MAP_H // h))
        rgb = bytearray()
        for row in rows:
            for ch in row:
                rgb += bytes(GRID_RGB[ch])
        self._imgs['map'] = _ppm(w, h, rgb).zoom(k)
        ox, oy = (MAP_W - w * k) // 2, (MAP_H - h * k) // 2
        m.create_image(ox, oy, image=self._imgs['map'], anchor='nw')
        i0, j1 = g['i0'], g['j1']

        def px(x, y):                          # SLAM frame (x forward, y left at the section start) -> canvas
            return ox + (x / GRID_RES - i0) * k, oy + (j1 + 1 - y / GRID_RES) * k

        def cell(c):
            return px((c[0] + 0.5) * GRID_RES, (c[1] + 0.5) * GRID_RES)

        x, y, th = pose
        c, sn = math.cos(th), math.sin(th)
        # forward camera field of view
        for a in (th + CAM_FOV / 2, th - CAM_FOV / 2):
            m.create_line(*px(x, y), *px(x + 0.6 * math.cos(a), y + 0.6 * math.sin(a)), fill=DIM, dash=(2, 3))
        # planned path and goal
        if s.get('path'):
            pts = [px(x, y)] + [cell(p) for p in s['path']]
            m.create_line(*[v for p in pts for v in p], fill=CYAN, width=2)
        for p, label in ((s.get('goal'), 'goal'), (s.get('target'), 'target')):
            if p:
                gx, gy = cell(p) if label == 'goal' else px(*p)
                m.create_oval(gx - 6, gy - 6, gx + 6, gy + 6, outline=MAGENTA, width=2)
                m.create_text(gx + 9, gy - 9, text=label, fill=MAGENTA, anchor='w', font=(FONT, 8))
        # distance beams
        for (name, bx, by, ang), mm in zip(SENSOR_POSES, s['ds']):
            sx, sy = x + bx * c - by * sn, y + bx * sn + by * c
            ex, ey = sx + mm / 1000 * math.cos(th + ang), sy + mm / 1000 * math.sin(th + ang)
            hit = mm < DS_MAX - 5
            m.create_line(*px(sx, sy), *px(ex, ey), fill=RED if hit else DIM, width=2 if hit else 1)
            if hit:
                hx, hy = px(ex, ey)
                m.create_oval(hx - 3, hy - 3, hx + 3, hy + 3, fill=RED, outline='')
        # camera detections this step (vision.process ran at pose 0: rotate into the map)
        obstacles, _, red, tiles = det

        def world(p):
            return x + p[0] * c - p[1] * sn, y + p[0] * sn + p[1] * c

        for p in obstacles:
            qx, qy = px(*world(p))
            m.create_line(qx - 3, qy - 3, qx + 3, qy + 3, fill=ORANGE, width=2)
            m.create_line(qx - 3, qy + 3, qx + 3, qy - 3, fill=ORANGE, width=2)
        for p in red:
            qx, qy = px(*world(p))
            m.create_oval(qx - 2, qy - 2, qx + 2, qy + 2, fill='#ff6060', outline='')
        for p in tiles:
            qx, qy = px(*world(p))
            m.create_oval(qx - 2, qy - 2, qx + 2, qy + 2, fill=BLUE if p[3] == 'blue' else GREEN, outline='')
        # tiles counted so far (Section 2)
        if s['section'] == 2:
            for colour, tx, ty in s['tiles']:
                qx, qy = px(tx, ty)
                m.create_rectangle(qx - 7, qy - 7, qx + 7, qy + 7, outline=BLUE if colour == 'blue' else GREEN, width=3)
        # robot: body circle + heading
        rx, ry = px(x, y)
        r = 0.045 / GRID_RES * k
        m.create_oval(rx - r, ry - r, rx + r, ry + r, outline=FG, width=2)
        hx, hy = px(x + 0.07 * c, y + 0.07 * sn)
        m.create_line(rx, ry, hx, hy, fill=FG, width=2, arrow='last')
        m.create_text(6, MAP_H - 8, anchor='w', fill=DIM, font=(FONT, 8),
                      text=f'pose x={x:+.2f} m  y={y:+.2f} m  heading={math.degrees(th):+.0f} deg')

    # ---- camera -----------------------------------------------------------
    def _draw_camera(self, img, mode, det):
        n = CAM_W * CAM_H
        if not img or len(img) < 4 * n:
            return
        raw = bytearray(3 * n)
        raw[0::3], raw[1::3], raw[2::3] = img[2::4], img[1::4], img[0::4]       # BGRA -> RGB
        self._imgs['raw'] = _ppm(CAM_W, CAM_H, raw).zoom(CAM_ZOOM)
        self.cam_raw.delete('all')
        self.cam_raw.create_image(0, 0, image=self._imgs['raw'], anchor='nw')

        proc = bytearray(3 * n)
        for v in range(CAM_H):
            scanned = v >= vision.ROW_MIN
            for u in range(CAM_W):
                i = 4 * (v * CAM_W + u)
                out = _classify(img[i + 2], img[i + 1], img[i], mode)
                if not scanned:
                    out = tuple(ch // 4 for ch in out)          # above the scan limit: ignored
                j = 3 * (v * CAM_W + u)
                proc[j:j + 3] = bytes(out)
        self._imgs['proc'] = _ppm(CAM_W, CAM_H, proc).zoom(CAM_ZOOM)
        cv = self.cam_proc
        cv.delete('all')
        cv.create_image(0, 0, image=self._imgs['proc'], anchor='nw')
        ylim = vision.ROW_MIN * CAM_ZOOM
        cv.create_line(0, ylim, CAM_W * CAM_ZOOM, ylim, fill=CYAN, dash=(3, 3))
        cv.create_text(4, ylim - 7, text='scan limit', fill=CYAN, anchor='w', font=(FONT, 7))

        obstacles, _, red, tiles = det
        for p in obstacles:
            u, v = _to_pixel(p)
            cv.create_line(u - 4, v, u + 4, v, fill=ORANGE, width=2)
        for p in red:
            u, v = _to_pixel(p)
            cv.create_oval(u - 2, v - 2, u + 2, v + 2, outline='#ffffff')
        for p in tiles:
            u, v = _to_pixel(p)
            cv.create_oval(u - 3, v - 3, u + 3, v + 3, outline='#ffffff', width=2)
        if mode == 'floor':
            note = ('Section 1 ("floor" mode): every 3rd column is scanned upwards from the bottom row. The first dark '
                    'pixel is the base of a cube (orange tick) -> camera obstacle in the map, projected onto the floor '
                    'with a pinhole model. Red floor (white circles) = the transition zone.')
        else:
            note = ('Section 2 ("maze" mode): each scanned column stops at the first white wall pixel. Blue/green '
                    'pixels before it are tile sightings (white rings), red = the end marker; the floor colour '
                    'sensor confirms them.')
        self.cam_note.configure(text=note + f'  This frame: {len(obstacles)} obstacle, {len(red)} red, '
                                            f'{len(tiles)} tile column(s).')

    # ---- colour sensor / beams --------------------------------------------
    def _draw_colour(self, rgb):
        name = perception.floor_color(rgb)
        self.swatch.itemconfigure(self.swatch_rect, fill=_hex(rgb))
        shown = {'red': RED, 'blue': BLUE, 'green': GREEN}.get(name, FG)
        self.colour_txt.configure(text=f'RGB {tuple(rgb)}  ->  {name}', fg=shown)

    def _draw_bars(self, ds):
        b = self.bars
        b.delete('all')
        for k, ((name, *_), mm) in enumerate(zip(SENSOR_POSES, ds)):
            y = 4 + 14 * k
            b.create_text(6, y + 5, text=name, fill=DIM, anchor='w', font=(FONT, 8))
            w = 260 * min(mm, DS_MAX) / DS_MAX
            colour = RED if mm < STOP_MM else ORANGE if mm < DS_MAX - 5 else '#4a4d57'
            b.create_rectangle(90, y, 90 + w, y + 10, fill=colour, outline='')
            b.create_text(400, y + 5, text=f'{mm:.0f}' if mm < DS_MAX - 5 else 'clear', fill=FG, anchor='e',
                          font=(FONT, 8))


def _classify(r, g, b, mode):
    """Pixel colour as vision.py sees it (same thresholds)."""
    if vision._is_red(r, g, b):
        return 230, 60, 60
    if mode == 'floor':
        if max(r, g, b) < vision.DARK_MAX:
            return 240, 160, 48                     # dark = cube / obstacle
        return 70, 72, 80                           # floor
    tile = vision._tile(r, g, b)
    if tile:
        return (62, 123, 250) if tile == 'blue' else (47, 179, 90)
    if min(r, g, b) > vision.WALL_MIN:
        return 235, 235, 240                        # wall
    return 40, 40, 46                               # maze floor


def _to_pixel(p):
    """Inverse of vision.process's floor projection (pose 0) -> canvas pixel."""
    d = p[0] - vision.CAM_X
    lat = p[1] / d
    u = vision.CX - 0.5 - lat * vision.F
    v = vision.CAM_HEIGHT * vision.F / d + vision.CY - 0.5
    return (u + 0.5) * CAM_ZOOM, (v + 0.5) * CAM_ZOOM


def main():
    try:
        root = tk.Tk()
    except Exception:                          # no display
        return
    StatusWindow(root)
    root.mainloop()


if __name__ == '__main__':
    main()
