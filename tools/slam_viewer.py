#!/usr/bin/env python3
"""Live SLAM viewer for the PeraBots controller (dev tool, not part of the submission).

    python3 tools/slam_viewer.py [snapshot.json]        (default: ~/perabots_slam.json)

Start Webots with the same path in the environment so the controller writes snapshots:
    PERABOTS_DEBUG=$HOME/perabots_slam.json webots PeraBots_UC/worlds/Arena.wbt

Right panel: the robot camera with the detection overlay.
Legend: white = free, black = occupied, grey = unknown, orange arrow = robot (SLAM pose),
blue line = planned path, red cross = current goal, grey cross = given-up frontier,
red dots = red floor seen by camera, red ring = camera target being driven to, purple dots = camera obstacle points.
Mouse wheel zooms, left-drag pans, 'a' re-fits the view.
"""

import base64
import json
import math
import os
import sys
import tkinter as tk

PATH = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/perabots_slam.json')
POLL_MS = 100


class Viewer:
    def __init__(self, root):
        self.root = root
        root.title('PeraBots SLAM viewer')
        self.label = tk.Label(root, anchor='w', font=('monospace', 10), justify='left')
        self.label.pack(side='bottom', fill='x')
        body = tk.Frame(root)
        body.pack(fill='both', expand=True)
        self.canvas = tk.Canvas(body, width=760, height=700, bg='#9a9a9a', highlightthickness=0)
        self.canvas.pack(side='left', fill='both', expand=True)
        side = tk.Frame(body)
        side.pack(side='right', fill='y')
        tk.Label(side, text='Robot camera + detections', font=('monospace', 10, 'bold')).pack()
        self.cam_canvas = tk.Canvas(side, width=400, height=400, bg='black', highlightthickness=0)
        self.cam_canvas.pack()
        self.cam_label = tk.Label(side, anchor='w', justify='left', font=('monospace', 9), wraplength=400)
        self.cam_label.pack(fill='x')
        self.cam_photo = None
        self.snap, self.mtime = None, 0
        self.scale, self.ox, self.oy = None, 0, 0     # px per metre, world->screen offset
        self.drag = None
        c = self.canvas
        c.bind('<MouseWheel>', lambda e: self.zoom(1.1 if e.delta > 0 else 1 / 1.1, e.x, e.y))
        c.bind('<Button-4>', lambda e: self.zoom(1.1, e.x, e.y))
        c.bind('<Button-5>', lambda e: self.zoom(1 / 1.1, e.x, e.y))
        c.bind('<ButtonPress-1>', lambda e: setattr(self, 'drag', (e.x, e.y)))
        c.bind('<B1-Motion>', self.pan)
        root.bind('a', lambda e: self.fit())
        self.poll()

    # ---- view transform: world (x right, y up) -> screen ---------------
    def sx(self, x):
        return self.ox + x * self.scale

    def sy(self, y):
        return self.oy - y * self.scale

    def fit(self):
        s = self.snap
        if not s:
            return
        res = s['res']
        pts = [(i * res, j * res) for i, j in s['occ'] + s['free']] + [tuple(s['pose'][:2])]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w < 50 or h < 50:                          # window not realised yet
            w, h = int(self.canvas['width']), int(self.canvas['height'])
        span_x, span_y = max(max(xs) - min(xs), 0.5) + 0.2, max(max(ys) - min(ys), 0.5) + 0.2
        self.scale = min(w / span_x, h / span_y)
        self.ox = w / 2 - (min(xs) + max(xs)) / 2 * self.scale
        self.oy = h / 2 + (min(ys) + max(ys)) / 2 * self.scale

    def zoom(self, k, px, py):
        if self.scale is None:
            return
        self.ox = px - (px - self.ox) * k
        self.oy = py - (py - self.oy) * k
        self.scale *= k
        self.draw()

    def pan(self, e):
        if self.drag:
            self.ox += e.x - self.drag[0]
            self.oy += e.y - self.drag[1]
            self.drag = (e.x, e.y)
            self.draw()

    # ---- data ----------------------------------------------------------
    def poll(self):
        try:
            m = os.path.getmtime(PATH)
            if m != self.mtime:
                with open(PATH) as f:
                    self.snap = json.load(f)
                self.mtime = m
                if self.scale is None:
                    self.fit()
                self.draw()
        except (OSError, ValueError):
            pass                                  # file missing or mid-write: try again
        self.root.after(POLL_MS, self.poll)

    def draw(self):
        s, c = self.snap, self.canvas
        if not s or self.scale is None:
            return
        c.delete('all')
        res = s['res']
        for cells, color in ((s['free'], '#f4f4f4'), (s['occ'], '#101010')):
            for i, j in cells:
                c.create_rectangle(self.sx(i * res), self.sy(j * res),
                                   self.sx((i + 1) * res), self.sy((j + 1) * res),
                                   fill=color, outline='')
        if len(s['path']) > 1:
            c.create_line(*[v for p in s['path'] for v in (self.sx(p[0]), self.sy(p[1]))],
                          fill='#1f5fd6', width=2)
        for x, y, kind in s.get('flags', []):                         # marked tiles / sighted tiles / red end marker
            col = {'blue': '#2050ff', 'green': '#10b010', 'red': '#d01010', 'start': '#d01010', 'entrance': '#d01010'}.get(kind.rstrip('?'), '#ff00ff')
            half = 0.125 * self.scale
            px, py = self.sx(x), self.sy(y)
            c.create_rectangle(px - half, py - half, px + half, py + half, outline=col, width=3,
                               dash=(4, 3) if kind.endswith('?') else None)
            c.create_text(px, py, text=kind, fill=col, font=('monospace', 9, 'bold'))
        for i, j in s.get('visits', []):
            c.create_rectangle(self.sx(i * res), self.sy(j * res), self.sx((i + 1) * res), self.sy((j + 1) * res),
                               fill='#d8e8ff', outline='')
        for x, y in s.get('blacklist', []):
            self.cross(x, y, '#666666')
        if s['goal']:
            self.cross(*s['goal'], '#d01010')
        if s.get('target'):
            px, py = self.sx(s['target'][0]), self.sy(s['target'][1])
            self.canvas.create_oval(px - 8, py - 8, px + 8, py + 8, outline='#d01010', width=3)
        for x, y in s.get('red_floor', []):
            self.dot(x, y, '#d01010')
        for x, y in s.get('cam_obstacles', []):
            self.dot(x, y, '#8a2be2')
        x, y, th = s['pose']
        pts = []
        for ang, r in ((0, 0.07), (2.5, 0.05), (-2.5, 0.05)):
            pts += [self.sx(x + r * math.cos(th + ang)), self.sy(y + r * math.sin(th + ang))]
        c.create_polygon(*pts, fill='#ff8c00', outline='black')
        info = '   '.join(f'{k}: {v}' for k, v in s.get('info', {}).items())
        self.draw_camera(s.get('camera'))
        self.label.config(text=f"{s['name']}  status={s['status']}"
                               f"{' RECOVERING' if s['recovering'] else ''}  step={s['steps']}  "
                               f"pose=({x:+.2f}, {y:+.2f}, {math.degrees(th):+.0f} deg)\n{info}")

    def draw_camera(self, cam):
        c, Z = self.cam_canvas, 4
        c.delete('all')
        if not cam:
            self.cam_label.config(text='no camera data')
            return
        self.cam_photo = tk.PhotoImage(data=base64.b64decode(cam['ppm'])).zoom(Z, Z)
        c.create_image(0, 0, image=self.cam_photo, anchor='nw')
        w, h = cam['w'] * Z, cam['h'] * Z
        for u in range(1, cam['w'], cam['col_step']):                  # scanned columns
            c.create_line(u * Z + 2, 0, u * Z + 2, 8, fill='#00e0e0')
        c.create_line(0, cam['horizon'] * Z, w, cam['horizon'] * Z, fill='#4080ff', dash=(4, 4))
        c.create_line(0, cam['row_min'] * Z, w, cam['row_min'] * Z, fill='#e0e000', dash=(2, 4))
        n_obs = n_red = n_tile = 0
        for u, v, kind in cam['marks']:
            x, y = u * Z + 2, v * Z + 2
            if kind == 'o':                                             # dark pixel = obstacle base
                n_obs += 1
                c.create_line(x, h, x, y, fill='#40ff40')              # green = floor seen up to here
                c.create_rectangle(x - 4, y - 4, x + 4, y + 4, outline='#ff40ff', width=2)
            elif kind == 'r':                                           # red floor
                n_red += 1
                c.create_oval(x - 4, y - 4, x + 4, y + 4, outline='#ff2020', width=2)
            else:                                                       # blue / green tile
                n_tile += 1
                c.create_oval(x - 4, y - 4, x + 4, y + 4, outline='#3070ff' if kind == 'b' else '#20e020', width=3)
        self.cam_label.config(text=f"magenta box = obstacle base (dark), red ring = red floor, blue/green ring = tile, green line = free floor\n"
                                   f"cyan ticks = scanned columns, blue = horizon, yellow = nearest-to-horizon row used\n"
                                   f"obstacle columns: {n_obs}   red columns: {n_red}   tile columns: {n_tile}")

    def cross(self, x, y, color):
        px, py = self.sx(x), self.sy(y)
        self.canvas.create_line(px - 5, py - 5, px + 5, py + 5, fill=color, width=2)
        self.canvas.create_line(px - 5, py + 5, px + 5, py - 5, fill=color, width=2)

    def dot(self, x, y, color):
        px, py = self.sx(x), self.sy(y)
        self.canvas.create_oval(px - 2, py - 2, px + 2, py + 2, fill=color, outline='')


if __name__ == '__main__':
    root = tk.Tk()
    Viewer(root)
    root.mainloop()
