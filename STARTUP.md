# Startup checklist (lab session)

How to get the robot and the PC running at the start of a session, then the commands for each task.
Why each step is needed is in `WORKLOG.md`. How the algorithms work is in `docs/HOW_IT_WORKS.md`.

Robot: mAGV `klemen`, `pic@10.8.134.125`, namespace `/klemen`, `ROS_DOMAIN_ID=26`, Zenoh.
"AGV" = a terminal on the robot (over ssh). "PC" = a terminal on the lab computer.

## 0. Easiest: the control panel (one window instead of many terminals)

Once per PC, so the panel can start programs on the robot without a password:
```bash
ssh-copy-id pic@10.8.134.125           # enter the robot password once
```
Every session (after the cart is straight and the PC is built, step 2):
```bash
~/AGV-lab/panel.sh                     # ./panel.sh --sim = simulation on this PC only
```
- **Check robot** shows the robot's branch and any `amsagv` program still running there.
- **agv ▶** starts `agv` on the robot with the `heading_offset` in the box. **Restart** sets
  odometry back to 0. **Cart is straight: use current H** sets the cart zero.
- The top line shows `gamma`, `H` and the odom/gps/estimate rates live.
- **STOP ROBOT** (or Esc) stops the controller and sends zero speed. Drive with the keys
  `u i o / j k l / m , .` or the arrow keys (space = stop), like teleop.
- One tab per task. Only one controller runs at a time, `localisation_gps` and `set_odom_frame`
  stop each other, and recordings go to `recordings/` with a new name each time.
- Every program's output is in its own tab at the bottom. Closing the window stops everything.

The rest of this file is the same thing by hand, in separate terminals.

## 1. PC: every new terminal

```bash
ROS                                    # alias: source ~/ros/setup.bash (domain 26, /klemen, Zenoh)
source ~/AGV-lab/install/setup.bash    # use this repository's code, NOT the old ~/ros/src
```

Without the second line `ros2 run amsagv ...` starts the old code in `~/ros/src`. Its
`localisation_gps.py` is the empty template, and its `control_line` has no path following.
Check: `ros2 pkg prefix amsagv` must print `/home/teamc6/AGV-lab/install/amsagv`.

Do not `source ~/AGV-lab/sim.bash` here: that one is for simulation only and cannot see the robot.

## 2. PC: once, or after a `git pull` that adds new files or nodes

```bash
cd ~/AGV-lab
git status                             # branch machine, nothing unexpected
ROS
colcon build --symlink-install         # writes build/ and install/ (ignored by git)
```

Python edits need no rebuild (`--symlink-install`). A rebuild is only needed after new files,
new nodes in `setup.py` or message changes.

## 3. AGV: every new terminal

```bash
ssh pic@10.8.134.125
source ~/ros/setup.bash                # sets Zenoh to connect to the lab router 10.8.134.137
```

## 4. AGV: update the code (only when the GitHub branch changed)

```bash
cd ~/ros
git status                             # local changes? commit or save them first, never just discard
git fetch origin && git checkout machine && git pull
colcon build --symlink-install && source ~/ros/setup.bash
```

Task 4 needs the `agv.py` from `machine`: it publishes the step distance `dd` in
`/odom` `twist.linear.x`.

## 5. AGV: make sure no old `agv` is running

```bash
ps aux | grep lib/amsagv | grep -v grep   # must be empty before you start agv
```

If an old launch or `agv` is still running, stop it (Ctrl+C in its terminal). Two `agv` processes on the
serial port give `SerialException: ... multiple access on port?` and a `gamma` that jumps between values.

## 6. AGV: start `agv` and check the cart-angle zero

Put the front cart **straight** (in line with the body), then run:

```bash
ros2 run amsagv agv
```

Look at the `enc: ... H=... gamma=...` line. `gamma` must be about **0°**. If it is not:

```bash
# Ctrl+C, then restart with the H value shown while the cart was straight
ros2 run amsagv agv --ros-args -p heading_offset:=<H>
```

History: 4660 (3 Nov), 4705 (17 Nov, code default), **1749** (1 Dec). Use `ros2 run`, not
`ros2 launch`: only `ros2 run` prints the `enc:` line on screen.

Keep this `agv` running for all tasks. To reset odometry to 0, Ctrl+C and start it again with
the same `heading_offset`.

## 7. Quick connection check (PC)

```bash
ros2 topic list | grep klemen          # /klemen/odom, /klemen/line, ... must be there
ros2 topic hz /klemen/odom             # about 50 Hz
ros2 topic hz /klemen/gps              # about 2 Hz (lab camera; needed for Task 4 only)
```

Nothing from `/klemen`: the AGV terminal did not `source ~/ros/setup.bash`, or `agv` is not running.

## 8. Commands per task

Write all numbers as floats (`0.5`, `90.0`). Parameters always go after `--ros-args`.

**Task 1: odometry**
```bash
PC:  ros2 launch amsagv rviz.launch.xml
PC:  ros2 run amsagv set_odom_frame      # then "2D Pose Estimate" on our (cyan) robot in Rviz
PC:  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.1 -p turn:=1.0
```
Order: place the robot, restart `agv`, clear the arrows, 2D Pose Estimate, drive.
Teleop: `i` forward, `,` back, `k` stop.

**Task 2: line following**
```bash
PC:  ros2 run amsagv control_line --ros-args -p wait_path:=false -p mode:=left    # center | left | right
```

**Task 2: point / pose / several points** (restart `agv` before each run, because coordinates are from the start pose)
```bash
PC:  ros2 run amsagv control_point_odom --ros-args -p x_ref:=0.5 -p y_ref:=0.2
PC:  ros2 run amsagv control_point_odom --ros-args -p x_ref:=0.5 -p y_ref:=0.3 -p phi_ref:=90.0
PC:  ros2 run amsagv control_point_odom --ros-args -p points:="[0.42, 0.15, 0.72, -0.15]"
```

**Task 3: path planning and path following**
```bash
AGV: ros2 run amsagv tag_reader
AGV: ros2 run amsagv front
PC:  ros2 run amsagv path_planning
PC:  ros2 run amsagv control_line          # waits for a path, v = 0.10 m/s
PC:  ros2 run amsagv display
```
Put the robot on the line just before the start tag. In `display`: **right click = start first**,
then **left click = goal**. After `GOAL tag X reached`, X is the next start, so only left-click the next goal.

**Task 4: localisation (EKF)**
```bash
PC:  ros2 run amsagv localisation_gps
PC:  ros2 launch amsagv rviz.launch.xml    # Odometry, GPS and Estimate (with covariance)
```
Then drive (teleop, or `control_line` from Task 2/3). The start pose is found after about 0.5 m of driving.
Or give the start heading: `--ros-args -p phi_init:=90.0` (deg, world frame).

## 9. Common problems

| Symptom | Cause | Fix |
|---|---|---|
| Nothing moves, `control_line` silent | `agv` (and `tag_reader` for Task 3) not running on the robot | step 6 |
| `CART FOLDED (\|gamma\|>100)` with the cart straight | cart-angle zero moved | step 6, new `heading_offset` |
| `SerialException ... multiple access on port` | two `agv` running | step 5 |
| PC sees no `/klemen` topics | AGV terminal not sourced / Zenoh | step 3 |
| `localisation_gps` does nothing / old behaviour | PC runs old `~/ros/src` code | step 1, second line |
| Path starts from the wrong tag | goal clicked before start | right click start, then left click goal |
| Odometry arrows vanish in Rviz | cart folded, arrows drawn at z = gamma | straighten the cart |
| Point/pose run makes a big loop | `agv` not restarted, odometry not 0 | restart `agv` |
| Parameter rejected | integer written for a float | `2.0`, not `2` |
