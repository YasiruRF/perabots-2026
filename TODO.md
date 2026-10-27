# PeraBots – to-do (submission deadline 2026-10-28)

## Open bugs
- [ ] Random maze seed 9 (end cell in the middle of a corridor): the car cannot reach the red marker it already touched and ends up sweeping the floor until time runs out. Cause not found. Test: `~/perabots_simtest/` (`gen.py 9`, then `run.sh`).
- [ ] Section 2 times vary a lot (90–235 s); tune `AWAY` / `visit_radius` / retries in `maze.py` and `navigator.py` with more seeds.

## Before submitting
- [ ] `diff PeraBots_UC/protos/TwoWheelRobot.proto` against the official one: only extensionSlot, bodyColor and the wheel x-shift may differ.
- [ ] Run once with the official `Arena.wbt` extensionSlot (sensors still load).
- [ ] Run from a clean copy (no `__pycache__`), start at Section 1 and at the Section 2 entrance.
- [ ] Update `CLAUDE.md` (it still mentions `debug_view.py`, now removed).
- [ ] Zip as `TeamName_Submission.zip` with the full project folder.

## Nice to have
- [ ] Section 1 speed (currently ~33–43 s to reach the maze).
- [ ] Test harness lives outside the repo (`~/perabots_simtest/`); copy it into the repo under `tools/` if you want to keep it.
