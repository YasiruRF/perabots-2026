# PeraBots – to-do (submission deadline 2026-10-28)

## Open bugs
- [ ] Random maze seed 9 (end cell in the middle of a corridor): the car cannot reach the red marker it already touched and ends up sweeping the floor until time runs out. Cause not found. Test: `~/perabots_simtest/` (`gen.py 9`, then `run.sh`).
- [ ] Section 2 times vary a lot (90–235 s); tune `AWAY` / `visit_radius` / retries in `maze.py` and `navigator.py` with more seeds.

## Before submitting
- [x] `diff` Arena.proto / Obstacles.proto against the official ones: identical.
- [x] `diff PeraBots_UC/protos/TwoWheelRobot.proto` against the official one: only extensionSlot and the wheel x-shift differ.
- [x] Forbidden-device grep on the controller: clean. Imports: stdlib + `controller` only (tkinter optional, guarded).
- [x] `main_controller.py` docstring no longer mentions `debug_view.py`.
- [ ] Run once in Webots: check the console status lines and the live status window (`config.GUI_ENABLED`).
- [ ] Run once with the official `Arena.wbt` extensionSlot (sensors still load).
- [ ] Run from a clean copy (no `__pycache__`), start at Section 1 and at the Section 2 entrance.
- [ ] `./make_submission.sh <TeamName>` -> `<TeamName>_Submission.zip`; submit via the link from the WhatsApp channel.

## Nice to have
- [ ] Section 1 speed (currently ~33–43 s to reach the maze).
- [ ] Test harness lives outside the repo (`~/perabots_simtest/`); copy it into the repo under `tools/` if you want to keep it.
