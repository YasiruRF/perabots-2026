# PeraBots 2026 — Autonomous Webots Robot Controller

Autonomous two-wheel robot simulation controller (`PeraBots_UC/`) built in **Python** for the **PeraBots University Category** robotics competition in **Webots**.

---

## Features

- **Multi-Section Navigation**: Handles competition arena sections including line/corridor navigation, maze solving, and target marker detection (`main_controller.py`, `maze.py`, `navigator.py`).
- **Rule-Compliant Controller**: Built strictly with Python standard library + Webots `controller` API.
- **Submission Packaging**: Automated packaging script (`make_submission.sh`) generating competition-ready `.zip` archives.

---

## Tech Stack

- **Simulator**: Webots (`TwoWheelRobot.proto`, `Arena.wbt`)
- **Language**: Python 3

---

## How to Run

1. Open the `PeraBots_UC/` Webots world in **Webots**.
2. Run the simulation with `main_controller.py` attached to the robot.
3. Package a submission archive:
   ```bash
   ./make_submission.sh <TeamName>
   ```

---

## License

MIT License — see [LICENSE](LICENSE).
