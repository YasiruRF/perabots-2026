"""Live status window, started by telemetry.py when the controller starts (display only).

Reads JSON lines on stdin: {"state": {...}} snapshots and {"event": "text"} log lines. It sends nothing
back: the robot stays fully autonomous. Closes when the controller exits (stdin reaches EOF). Exits
quietly if tkinter or a display is not available - the run is not affected either way.
"""

import json
import queue
import sys
import threading

try:
    import tkinter as tk
except Exception:
    sys.exit(0)

BG, PANEL, FG, DIM = '#1e1f24', '#2a2c33', '#e8e8ea', '#8c8f99'
RED, BLUE, GREEN, PATH = '#e5484d', '#3e7bfa', '#2fb35a', '#f0a030'
LED_OFF = '#3a3c44'
FONT = 'Helvetica'
MAP_W, MAP_H, MAP_PAD = 460, 300, 24


class StatusWindow:
    def __init__(self, root):
        self.root, self.msgs = root, queue.Queue()
        self.section, self.path = None, []
        root.title('PeraBots 2026 - main_controller live status')
        root.configure(bg=BG)
        root.resizable(False, False)

        tk.Label(root, text='PeraBots 2026  |  University Category - Phase 1', bg=BG, fg=FG,
                 font=(FONT, 14, 'bold')).grid(row=0, column=0, columnspan=4, sticky='w', padx=12, pady=(10, 2))
        self.phase = tk.Label(root, text='waiting for the simulation...', bg=BG, fg=DIM, font=(FONT, 11))
        self.phase.grid(row=1, column=0, columnspan=4, sticky='w', padx=12, pady=(0, 8))

        self.val = {}
        for col, (key, label) in enumerate((('section', 'MAZE SECTION'), ('speed', 'SPEED'),
                                            ('time', 'SIM TIME'), ('distance', 'DISTANCE'))):
            self.val[key] = self._tile(2, col, label, FG)
        for col, (key, label, colour) in enumerate((('red', 'red_tile', RED), ('blue', 'blue_tile', BLUE),
                                                    ('green', 'green_tile', GREEN))):
            self.val[key] = self._tile(3, col, label, colour)

        leds = tk.Frame(root, bg=PANEL)
        leds.grid(row=3, column=3, sticky='nsew', padx=6, pady=6)
        tk.Label(leds, text='MAJORITY LED', bg=PANEL, fg=DIM, font=(FONT, 9, 'bold')).pack(pady=(8, 2))
        row = tk.Frame(leds, bg=PANEL)
        row.pack()
        self.led = {}
        for name in ('blue', 'green'):
            c = tk.Canvas(row, width=34, height=34, bg=PANEL, highlightthickness=0)
            c.pack(side='left', padx=6, pady=4)
            self.led[name] = (c, c.create_oval(3, 3, 31, 31, fill=LED_OFF, outline=''))
        self.majority = tk.Label(leds, text='-', bg=PANEL, fg=FG, font=(FONT, 11, 'bold'))
        self.majority.pack(pady=(0, 8))

        self.map_title = tk.Label(root, text='Path (odometry, start = origin)', bg=BG, fg=DIM, font=(FONT, 9, 'bold'))
        self.map_title.grid(row=4, column=0, columnspan=4, sticky='w', padx=12, pady=(8, 0))
        self.map = tk.Canvas(root, width=MAP_W, height=MAP_H, bg=PANEL, highlightthickness=0)
        self.map.grid(row=5, column=0, columnspan=4, padx=12, pady=4)

        tk.Label(root, text='Events', bg=BG, fg=DIM, font=(FONT, 9, 'bold')).grid(
            row=6, column=0, columnspan=4, sticky='w', padx=12, pady=(6, 0))
        self.log = tk.Text(root, width=64, height=9, bg=PANEL, fg=FG, relief='flat', highlightthickness=0, font=('Courier', 9),
                           state='disabled', wrap='word')
        self.log.grid(row=7, column=0, columnspan=4, padx=12, pady=(2, 12))

        threading.Thread(target=self._read, daemon=True).start()
        root.after(100, self._poll)

    def _tile(self, row, col, label, colour):
        f = tk.Frame(self.root, bg=PANEL, width=110, height=70)
        f.grid(row=row, column=col, sticky='nsew', padx=6, pady=6)
        tk.Label(f, text=label, bg=PANEL, fg=DIM,
                 font=(FONT, 9, 'bold')).pack(padx=14, pady=(8, 0))
        v = tk.Label(f, text='-', bg=PANEL, fg=colour, font=(FONT, 20, 'bold'))
        v.pack(padx=14, pady=(0, 8))
        return v

    # ---- input ------------------------------------------------------------
    def _read(self):
        for line in sys.stdin:
            try:
                self.msgs.put(json.loads(line))
            except ValueError:
                pass
        self.msgs.put(None)                   # controller gone

    def _poll(self):
        try:
            while True:
                m = self.msgs.get_nowait()
                if m is None:
                    self.root.destroy()
                    return
                if 'event' in m:
                    self._log(m['event'])
                if 'state' in m:
                    self._show(m['state'])
        except queue.Empty:
            pass
        self.root.after(100, self._poll)

    # ---- output -----------------------------------------------------------
    def _log(self, text):
        self.log.configure(state='normal')
        self.log.insert('end', text + '\n')
        self.log.see('end')
        self.log.configure(state='disabled')

    def _show(self, s):
        sec = s['section']
        if sec != self.section:               # each section maps in its own odometry frame
            self.section, self.path = sec, []
        if s['pose'] and (not self.path or self.path[-1] != tuple(s['pose'])):
            self.path.append(tuple(s['pose']))

        self.val['section'].configure(text=str(sec) if sec else '-')
        self.val['speed'].configure(text=f"{s['speed']:.2f} m/s")
        self.val['time'].configure(text=f"{s['t']:.1f} s")
        self.val['distance'].configure(text=f"{s['distance']:.2f} m")
        self.val['red'].configure(text=str(s['red']))
        show_counts = sec == 2
        self.val['blue'].configure(text=str(s['blue']) if show_counts else '-')
        self.val['green'].configure(text=str(s['green']) if show_counts else '-')

        if s['done']:
            self.phase.configure(text='FINISHED - stopped on the end cell (red_tile 3)', fg=GREEN)
        elif sec == 1:
            self.phase.configure(text='Section 1 - obstacle navigation to the transition zone', fg=FG)
        elif sec == 2:
            self.phase.configure(text='Section 2 - exploring the maze, counting blue / green tiles', fg=FG)
        for name, (c, oval) in self.led.items():
            c.itemconfigure(oval, fill=(BLUE if name == 'blue' else GREEN) if s['majority'] == name else LED_OFF)
        self.majority.configure(text=s['majority'].upper() if s['majority'] else '-')
        self.map_title.configure(text=f'Section {sec} path (odometry, origin = where the section started)' if sec
                                 else 'Path')
        self._draw_map(s['tiles'] if sec == 2 else [])

    def _draw_map(self, tiles):
        m = self.map
        m.delete('all')
        pts = self.path + [(x, y) for _, x, y in tiles] + [(0.0, 0.0)]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        scale = min((MAP_W - 2 * MAP_PAD) / max(max(xs) - min(xs), 0.5),
                    (MAP_H - 2 * MAP_PAD) / max(max(ys) - min(ys), 0.5))
        cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2

        def px(x, y):                          # x forward -> right, y left -> up
            return MAP_W / 2 + (x - cx) * scale, MAP_H / 2 - (y - cy) * scale

        bar = 0.25 * scale
        m.create_line(10, MAP_H - 10, 10 + bar, MAP_H - 10, fill=DIM, width=2)
        m.create_text(14 + bar, MAP_H - 10, text='0.25 m', fill=DIM, anchor='w', font=(FONT, 8))
        if len(self.path) > 1:
            m.create_line(*[c for p in self.path for c in px(*p)], fill=PATH, width=2)
        x0, y0 = px(0.0, 0.0)
        m.create_rectangle(x0 - 5, y0 - 5, x0 + 5, y0 + 5, outline=RED, width=2)
        for color, x, y in tiles:
            tx, ty = px(x, y)
            m.create_rectangle(tx - 7, ty - 7, tx + 7, ty + 7, fill=BLUE if color == 'blue' else GREEN, outline='')
        if self.path:
            rx, ry = px(*self.path[-1])
            m.create_oval(rx - 5, ry - 5, rx + 5, ry + 5, fill=FG, outline='')


def main():
    try:
        root = tk.Tk()
    except Exception:                          # no display
        return
    StatusWindow(root)
    root.mainloop()


if __name__ == '__main__':
    main()
