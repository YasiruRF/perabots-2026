"""
main_controller.py - entry point (name is fixed by the rulebook, do not rename).

Files in this folder (rulebook 4.5: all helpers must stay in controllers/main_controller/):
  config.py          constants and tuning values
  hardware.py        device setup, Hardware.read() -> Readings, drive(), show_majority()
  perception.py      colour-sensor reading -> floor colour
  obstacle_course.py Section 1 obstacle navigation
  maze.py            Section 2 maze exploration + majority colour
  navigator.py, slam.py, vision.py  occupancy-grid SLAM, frontier planning, camera floor analysis
  telemetry.py       console status lines (speed, section, red/blue/green tile counts) + live window link
  gui.py             live status window, started by telemetry.py (display only; config.GUI_ENABLED)

Flow: SECTION1 -> SECTION2 -> DONE (LED on, stopped).
Red markers met on the way: 1 = start zone, 2 = transition zone / maze entrance, 3 = maze end cell (stop).
"""

import perception
from hardware import Hardware
from obstacle_course import ObstacleCourse
from maze import Maze
from telemetry import Telemetry

hw = Hardware()
section1 = ObstacleCourse()
section2 = Maze()
log = Telemetry()
state = None      # decided on the first step: evaluators may place the car at the Section 2 entrance (rulebook 4.6)

while hw.step():
    r = hw.read()
    t = hw.time()
    if state is None:
        state = 'SECTION2' if perception.on_maze_floor(r.camera_image) else 'SECTION1'
        log.start(t, 2 if state == 'SECTION2' else 1)

    if state == 'SECTION1':
        left, right, finished = section1.step(r)
        hw.drive(left, right)
        if finished:
            state = 'SECTION2'
            log.enter_section2(t)
        explorer = section1.explorer

    elif state == 'SECTION2':
        left, right, finished = section2.step(r)
        hw.drive(left, right)
        for x, y, color in section2.tiles[len(log.tiles):]:     # tiles the floor sensor counted this step
            log.tile(t, color, x, y)
        if section2.settling:
            log.reach_end(t)                                    # red_tile = 3: rolled onto the end cell
        if finished:
            hw.stop()
            majority = section2.majority_color()
            hw.show_majority(majority)  # must happen within 3 s of arriving
            log.finish(t, majority, section2.end_offset)
            state = 'DONE'
        explorer = section2.explorer

    else:  # DONE: stay stopped with the LED on
        hw.stop()

    log.update(t, r, explorer)
