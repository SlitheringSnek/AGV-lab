# AMS laboratory practice: mAGV (team C6)

ROS 2 (Lyrical) code for the miniature AGV of the Autonomous Mobile Systems lab (UL FE, 2026/27):
odometry, line following, control to a point/pose, path planning with path following, and
localisation with an Extended Kalman Filter.

| Task | What | Code (`src/amsagv/amsagv/`) |
|---|---|---|
| 1 | Odometry of the AGV (front cart drives, body follows) | `agv.py` (`handle_timer`) |
| 2 | Line following, crossroads (left/right edge) | `control_line.py` (`analyse_line`, `handle_line`) |
| 2 | Control to a point, a pose and through a sequence of points | `control_point_odom.py` |
| 3 | Shortest path with A*, path → actions | `planning.py` (`find_path`, `generate_actions`) |
| 3 | Path following along the actions (NFC tags + travelled distance) | `control_line.py` (`handle_tag`, `handle_actions`) |
| 4 | Localisation: EKF with odometry + virtual GPS | `localisation_gps.py` (`Ekf`) |

How each algorithm works, with the equations: [`docs/HOW_IT_WORKS.md`](docs/HOW_IT_WORKS.md).
A* in detail: [`docs/ASTAR_NOTES.md`](docs/ASTAR_NOTES.md) and the step-through animation
[`docs/astar_animation.html`](docs/astar_animation.html). Lab notes and measurements: [`WORKLOG.md`](WORKLOG.md).
Start of a lab session (setup, cart-angle zero, commands, common problems): [`STARTUP.md`](STARTUP.md).
Defence checklist (what to show for each task, expected results, how to explain it): [`docs/DEFENSE.md`](docs/DEFENSE.md).
Control panel (all programs in one window): `./panel.sh` ([`tools/agv_panel.py`](tools/agv_panel.py)).

## Build

The repository root is a colcon workspace (packages `amsagv` and `amsagv_msgs` in `src/`):

```bash
cd <repository root>
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The robot and the PC need `ROS_DOMAIN_ID`, `ROS_NAMESPACE` (e.g. `/klemen`) and `RMW_IMPLEMENTATION`
as set in `setup.bash`. "AGV" below = a terminal on the robot, "PC" = a terminal on the lab computer.

## Run

**Before every session (cart-angle zero):** run `agv` and look at its `enc: ... H=... gamma=...` line
with the front cart straight. `gamma` must be about 0°. If not, restart it with the `H` value shown:
`ros2 run amsagv agv --ros-args -p heading_offset:=<H>` (it moved from 4705 to 1749 on 2026-12-01,
see `WORKLOG.md`). Never run two `agv` at the same time (serial port).

### Task 1: odometry
```bash
AGV: ros2 run amsagv agv
PC:  ros2 run teleop_twist_keyboard teleop_twist_keyboard
PC:  ros2 run amsagv set_odom_frame        # then "2D Pose Estimate" in Rviz
PC:  ros2 launch amsagv rviz.launch.xml
```

### Task 2: line following and control to a point/pose
```bash
AGV: ros2 run amsagv agv
AGV: ros2 run amsagv tag_reader            # optional: PC ros2 run amsagv tag_beep
PC:  ros2 run amsagv control_line --ros-args -p wait_path:=false -p mode:=left   # center | left | right

PC:  ros2 run amsagv control_point_odom --ros-args -p x_ref:=0.5 -p y_ref:=0.2                   # point
PC:  ros2 run amsagv control_point_odom --ros-args -p x_ref:=0.5 -p y_ref:=0.3 -p phi_ref:=90.0  # pose
PC:  ros2 run amsagv control_point_odom --ros-args -p points:="[0.42, 0.15, 0.72, -0.15]"       # points
```
Point/pose coordinates are in the odom frame (origin = pose when `agv` was started; restart `agv`
before each run). Write all numbers as floats.

### Task 3: path planning and path following
```bash
AGV: ros2 run amsagv agv
AGV: ros2 run amsagv tag_reader
AGV: ros2 run amsagv front
PC:  ros2 run amsagv path_planning
PC:  ros2 run amsagv control_line          # waits for a path, default v = 0.10 m/s
PC:  ros2 run amsagv display               # right click: start tag, left click: goal tag
```
Put the robot on the line just before the start tag. After `GOAL tag X reached` the display uses X as
the next start, so a left click on the next goal is enough. Planner alone:
`python3 -m amsagv.planning` (in `src/amsagv`) prints the path and actions for 2 → 12.

### Task 4: localisation (EKF)
```bash
AGV: ros2 run amsagv agv                   # publishes /odom with dd (twist.linear.x) and gamma
PC:  ros2 run amsagv localisation_gps      # /odom + /gps (lab camera, 2 Hz) -> /estimate
PC:  ros2 launch amsagv rviz.launch.xml    # displays Odometry, GPS and Estimate (with covariance)
```
Drive the robot (teleop or `control_line`). The start heading is found after 0.5 m of driving; or
give it: `--ros-args -p phi_init:=90.0` (deg, world frame).

## Testing without the robot

```bash
python3 tools/ekf_offline_test.py          # EKF: Jacobians, simulated drive, start-pose fit (no ROS)
```
Path following in simulation: in each terminal `source sim.bash` (local-only ROS, cannot reach a
robot), then `ros2 run amsagv sim_path_agv` (fake `agv` + `tag_reader`), `control_line`,
`path_planning` and `display` as in Task 3.

## On another computer (no robot, no ROS needed)

```bash
git clone -b machine https://github.com/SlitheringSnek/AGV-lab.git && cd AGV-lab
pip install numpy                          # only dependency of the two commands below
cd src/amsagv && python3 -m amsagv.planning && cd ../..   # A*: path and actions for 2 -> 12
python3 tools/ekf_offline_test.py          # EKF: Jacobian check, simulated drive, start-pose fit
```
Open `docs/astar_animation.html` in a browser (A* step by step). Explanations for the presentation:
`docs/HOW_IT_WORKS.md`, `docs/ASTAR_NOTES.md`; what was measured on which day: `WORKLOG.md`.
The ROS nodes, the panel and the simulation (`sim.bash`) need ROS 2 Lyrical.

## Repository

```
src/amsagv/amsagv/   nodes (see table above); graph_gen.py = map (tags, distances), world.py = NFC chip -> tag
src/amsagv_msgs/     messages (LineStamped, TagStamped, ActionsStamped, ...)
tools/               odometry calibration with the lab camera (odom_calib.py, runs 1-3), EKF offline test
docs/                explanations for the presentation
vaje-pdf/            lab instructions (task 1-2, intro, slides)
WORKLOG.md           what was done and measured each lab day
```
