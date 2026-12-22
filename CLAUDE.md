# Context for Claude (AMS lab, mAGV, team C6)

University lab (Autonomous Mobile Systems, UL FE 2026/27). The code is handed to the professor, demonstrated
live on the robot and **defended** (the student must explain how everything works). All four tasks work on the
robot (state 22 Dec 2026). Remaining work is preparing the defence, not new features.

## Read first
- `README.md`: tasks → files, build, running on another computer.
- `docs/DEFENSE.md`: per task what the lab sheet asked, the code, how to show it, expected numbers, what to say, status.
- `docs/HOW_IT_WORKS.md`: equations and explanations (odometry, line following, point/pose control, A*, EKF).
- `WORKLOG.md`: chronological lab notes, measurements, every bug and why it was fixed the way it was.
- `STARTUP.md`: start of a lab session. `docs/ASTAR_NOTES.md`: A* in detail.
- Lab sheets: `vaje-pdf/` (`ams-lab-task1..4.pdf`, `ams-lab-intro.pdf`, `magv.pdf` = robot geometry). This folder
  is **not in git** (course material, public repo); the student brings it separately.

## Tasks and code (`src/amsagv/amsagv/`)
| Task | File |
|---|---|
| 1 Odometry (front cart drives, body follows; D = 0.1207 m rear axle → swivel joint) | `agv.py` |
| 2a Line following (left/right edge at forks, tight 7.5 cm curves: cart held at 80°, min speed 3 cm/s, lost-line search) | `control_line.py` |
| 2b Point, pose, sequence of points | `control_point_odom.py` |
| 3 A* (`find_path`), actions (`generate_actions`); path following with NFC tags + distance | `planning.py`, `control_line.py` |
| 4 EKF: prediction from odometry, correction from the virtual GPS (2 Hz, ±4 cm), χ² gate, stale-GPS skip | `localisation_gps.py` |

Tools: `panel.sh` / `tools/agv_panel.py` (Tk panel that runs everything; robot programs over ssh),
`tools/ekf_offline_test.py` (EKF test without ROS or robot), `tools/odom_calib.py` (odometry vs camera).

## Setup facts
- Robot `pic@10.8.134.125` (lab network only), runs `agv`, `tag_reader`, `front`; controllers run on the lab PC.
  ROS 2 Lyrical, zenoh, namespace `/klemen`. Simulation/tests: `source sim.bash` (isolated, `/simtest`).
- Cart-angle zero `heading_offset` 1749. Branch `machine` (the student pushes; Claude has no GitHub credentials).
- Never commit `recordings/` (runs, logs, bags), `vaje-pdf/`, or anything with a token/password.

## The student
Explain simply and concretely, with the numbers from the robot runs; they need to understand it well enough to
answer the professor's questions. A good way to help at home: quiz them on `docs/DEFENSE.md` (the "Explain" and
"Q:" parts), or walk through a function line by line.
