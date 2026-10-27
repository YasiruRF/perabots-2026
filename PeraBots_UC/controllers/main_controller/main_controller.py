"""
main_controller.py - entry point (name is fixed by the rulebook, do not rename).

Files in this folder (rulebook 4.5: all helpers must stay in controllers/main_controller/):
  config.py          constants and tuning values
  hardware.py        device setup, Hardware.read() -> Readings, drive(), show_majority()
  perception.py      colour-sensor reading -> floor colour
  obstacle_course.py Section 1 obstacle navigation
  maze.py            Section 2 maze exploration + majority colour
  navigator.py, slam.py, vision.py  occupancy-grid SLAM, frontier planning, camera floor analysis
  debug_view.py      optional live-debug output (off unless PERABOTS_DEBUG / PERABOTS_LOG are set)

Flow: SECTION1 -> SECTION2 -> DONE (LED on, stopped).
"""

from hardware import Hardware
from obstacle_course import ObstacleCourse
from maze import Maze

hw = Hardware()
section1 = ObstacleCourse()
section2 = Maze()
state = 'SECTION1'
# TODO: evaluators may drop the robot directly at the Section 2 entrance
# (rulebook 4.6) - decide here how to detect that and start in 'SECTION2'.

while hw.step():
    r = hw.read()

    if state == 'SECTION1':
        left, right, finished = section1.step(r)
        hw.drive(left, right)
        if finished:
            state = 'SECTION2'

    elif state == 'SECTION2':
        left, right, finished = section2.step(r)
        hw.drive(left, right)
        if finished:
            hw.stop()
            hw.show_majority(section2.majority_color())  # must happen within 3 s of arriving
            state = 'DONE'

    else:  # DONE: stay stopped with the LED on
        hw.stop()
