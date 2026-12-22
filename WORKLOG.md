# AMS lab – work log

Robot: mAGV `klemen` (10.8.134.125), ROS 2 Lyrical, namespace `/klemen`, `ROS_DOMAIN_ID=26`.
Code: `~/ros/src/amsagv` (package built with `colcon build --symlink-install`, so Python edits
take effect without rebuilding).

---

## 2026-11-03 – Task 1 (odometry) and start of Task 2 (control)

### 1. Reading the encoders

**What:** In `agv.py`, the 50 Hz timer now prints the wheel encoders `L`, `R`, the cart encoder `H`,
and the change since the previous print, five times per second. The print can be switched
off with `-p debug:=false`.

**Why:** Before writing any odometry we needed to see the raw data: which way each encoder counts,
how many ticks a metre is, and what `H` measures.

### 2. Manual driving with the keyboard

```bash
# robot
ros2 run amsagv agv
# PC
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.1 -p turn:=1.0
```

Findings:
- `i` = forward (towards the front cart), `,` = back, `k` = stop. `m` is *back + turn*, not straight back.
- **The left encoder counts down when driving forward, the right one counts up.**
- The robot stops shortly after the key is released (watchdog in the motor driver).
- When reversing, the front cart can fold round 180°. After that the robot "does whatever it
  wants". Straighten the cart by hand.

### 3. Calibration measurements

| Quantity | Measurement | Result |
|---|---|---|
| Wheel ticks per metre | clean straight run, 0.50 m measured: ΔL = −55640, ΔR = +55565 | **K = 111 200 ticks/m** |
| Cart encoder resolution | cart turned ±90° by hand: ΔH ≈ +2040 / −2068 | **8192 ticks/turn** (13-bit), 1303.8 ticks/rad |
| Cart straight (zero) | `H` with cart straight | **4660**; `H` wraps every 8192, the value repeats after a full turn |
| Distance between driven wheels | 360° cart rotation: dsR − dsL = 0.306 m → 0.306/2π; ruler: 49 mm centre to centre | **L = 0.0487 m** |
| Rear axle → swivel joint | ruler, rear axle to swivel joint (matches the 120.7 mm in `magv.pdf`) | **D = 0.1207 m** |

Notes:
- An earlier 70 cm run gave ~119 000 ticks/m, but that run ended with a disturbance, so it was not used.
- `agvapi.py` uses `AXIS_LENGTH = 0.075` in `set_vel()`. The real value is 0.049, so the robot turns
  about 1.5× faster than the commanded `w`. This does not affect odometry. The lab file was left unchanged.
- Small drift to the right on straight runs (~2 cm per 50 cm) that the encoders don't see.
  Probably the two wheels differ slightly in diameter (a systematic odometry error).

### 4. Odometry (in `agv.py`)

**Kinematic model** (from the diagram in the Task 2 slides): the **driven wheels are on the front
cart** (differential drive). The rear wheels of the body are passive. The cart is attached with a
swivel joint at distance `D` in front of the rear axle. `gamma` is the cart angle relative to the
body and is measured directly by the `H` encoder.

```
dsL = -dL / K,  dsR = dR / K               wheel displacements (left encoder inverted)
gamma = wrap((H - 4660) / 1303.8)          cart angle, + = left
ds_s  = (dsR + dsL) / 2                    cart travel
fd   += ds_s                               travelled distance of the cart (line.distance)
ds    = ds_s * cos(gamma)                  rear-axle travel
dphi  = ds_s * sin(gamma) / D              body rotation
x += ds * cos(phi + dphi/2)                2nd-order Runge-Kutta (midpoint) integration
y += ds * sin(phi + dphi/2)
phi = wrap(phi + dphi)
```

Published on `/klemen/odom` (`pose = (x, y, phi)`, `position.z = gamma`, as the template expects) and
`/klemen/line` (`heading = gamma`, `distance = fd`).

ROS parameters: `ticks_per_m`, `heading_offset`, `joint_dist`, `debug`.

**Mistake and correction:** the first version assumed the driven wheels were on the body, with a
passive cart. That model was used for the RViz tests below. It explains why turning in place
(`j`/`l`) produced a fan of arrows without the body turning: in reality only the cart was spinning.
The model was corrected after reading the Task 2 slides. **The corrected model has not been tested
on the robot yet.**

### 5. Verification in RViz

```bash
# PC, separate terminals
ros2 run amsagv set_odom_frame
ros2 launch amsagv rviz.launch.xml
ros2 run teleop_twist_keyboard teleop_twist_keyboard ...
```

- Use the *2D Pose Estimate* tool on top of the robot's own coloured model (ours = **cyan**).
  The coloured models are the robots' real positions from the lab's camera system.
- Order: place robot → restart `agv` (odometry = 0) → clear arrows → 2D Pose Estimate → drive.
- The odometry arrows roughly followed the robot. Most error came from turning in place and from
  placing the initial pose.
- **Gotcha:** arrows disappeared completely once. The cause was `position.z = gamma`: with the cart
  folded (`gamma` = −2.49 rad), RViz draws the arrows 2.5 m below the floor. Straighten the cart.
- Arrows appear in bursts because the Odometry display only adds one per 5 cm / 0.1 rad
  (Position/Angle Tolerance).

### 6. Task 2 – first implementation (NOT TESTED YET)

**`control_line.py` – line following**
- Error `e = sign * (left + right) / 2` (line position under the sensor, 0 = centre).
- PD control `w = kp*e + kd*de`, speed `v = v0 * max(0.3, 1 - |e|)` (slower in sharp turns).
- Line lost: keep the last error at half speed for `lost_max` samples (0.3 s), then stop.
- Parameters: `v` (0.1), `kp` (2.0), `kd` (0.0), `sign` (1.0, set to −1 if it steers away), `lost_max`.
- Tags: `tag_reader` (robot) + `tag_beep` (PC) beep on every NFC tag.

**`control_point_odom.py` – drive to a point using odometry**
- Controls the cart, because that's where the driven wheels are: joint position
  `(x + D cos phi, y + D sin phi)` and heading `phi + gamma`.
- `ws = kw * alpha`, `vs = kv * dist * max(0, cos(alpha))`, saturated to `v_max` / `w_max`.
  Stops within `tol` (2 cm).
- Target in the odom frame: `-p x_ref:=0.4 -p y_ref:=0.2`.

### Open items / next session
1. Re-test odometry with the corrected model (straight run, curves, RViz against the cyan model).
2. Test line following: check `sign`, tune `kp`/`kd`.
3. Test `control_point_odom`.
4. Optional: correct the wheel-diameter mismatch (UMBmark).

---

## 2026-11-10 – Simulation test, first real line-following runs, crossroads

### 1. `vaje-pdf/amsagv-new_code` vs our code

The new folder is the **unfilled lab template**. 20 files are byte-identical to ours. The 3 that
differ (`agv.py`, `control_line.py`, `control_point_odom.py`) still have `#TODO` / `v, w = 0, 0`
stubs there; ours are supersets of them. **Nothing to integrate.**

### 2. Simulation test (no hardware)

`/tmp/agvsim/sim_agv.py` replaces `Agv` with a simulated robot (cart kinematics, measured K, L, D,
heading offset/wrap, the real `set_vel()` mapping incl. `AXIS_LENGTH = 0.075`, 0.3 s watchdog) and
runs our **unchanged** `agv.py`. `run.sh point|line <s> [params]` starts it plus the controller on
ROS domain 99, localhost-only, namespace `/simtest`. `/tmp` is wiped on reboot.

Results:
- **Odometry:** estimate = simulated truth to the mm in all runs (signs, K, kinematics consistent).
  Does NOT verify the real `gamma` sign.
- **Line following** (assumed sensor geometry, 3 cm ahead of the wheels): 1 cm start offset corrected
  in ~1 s, 0.5 m arc tracked with 2.6 mm offset, no oscillation, with the default gains.
- **Point control:** all goals reached, but a goal behind the robot folded the cart to **−152°**.

### 3. Fix: cart-angle limit in `control_point_odom.py`

If |gamma| > `gamma_max` and the controller wants to turn the cart further, creep forward at
`v_turn` and hold gamma with `ws = vs*sin(gamma)/D - kg*(excess)`. Parameters: `gamma_max` (70.0 deg),
`v_turn` (0.05), `kg` (3.0). After the fix, max |gamma| was 75° in all 6 test goals (the extra ~5° is the
1.54× turn-rate error from `AXIS_LENGTH`). The debug print now also shows gamma.

Notes:
- The robot always stops ~2 cm short: it stops as soon as it is inside `tol`. Lower `tol` if needed.
- The `RCLError: ... context is invalid` traceback on Ctrl-C (or SIGTERM) is a shutdown race. It is
  harmless: the motors are still stopped by `Agv.__exit__`.
- **Not tested on the robot yet.**

### 4. Gotcha: ROS parameters need `--ros-args`

`ros2 run amsagv control_line -p v:=0.0` **silently ignores** the parameter. Correct:

```bash
ros2 run amsagv control_line --ros-args -p v:=0.0 -p kp:=1.5
```

Float parameters must be written as floats (`kp:=2.0`, not `2`), or ROS rejects the type.
The `-p x_ref:=…` example in the 2026-11-03 entry needs `--ros-args` too.

### 5. Line sensor on the real robot

Raw values with the robot standing on the line (read directly with `Agv`, motors not driven):

```
[47, 25, 55, 163, 184, 147, 37]   → tape BRIGHT (~160–190), floor DARK (~25–55)
```

- 7 sensors, **index 0 = right, index 6 = left** (confirmed: `sign = +1` steers the right way).
- Tape width ≈ 2.9 sensor spacings (edges at 2.47 and 5.38) → `half_width = 1.45`.
- The lab's `find_line_edges()` returns exactly `left = 1.0, right = -1.0` when **all** sensors are bright
  (no contrast, e.g. a crossing), and NaN when all are dark. Its edge formulas are slightly asymmetric
  (≈ −0.1 bias with a centred line), so we no longer use it for control.

### 6. First line-following runs and fixes (`control_line.py`)

**First run** (old code; the `-p v:=0.05 -p kp:=2.0` was ignored, so it ran with v=0.1, kp=2.0):
the cart jerked sharply left/right, ran off the line and sometimes the robot drove **backwards**.

Causes:
- On line loss it kept the last error at 15 % speed but full `w` for 0.3 s → cart spun in place, and
  the sensor (in front of the driven wheels) swept back and forth across the line.
- No cart-angle limit → cart folded past 90° → the cart pushes the body backwards.
- The all-bright `(1, -1)` reading gave e = 0 and it drove straight on.

Fixes:
- **Stops immediately** when there is no line.
- Line position = **centroid** of the raw values above the mid threshold, error `e = (pos − 3)/3`
  (+1 = line on the left).
- `w` saturated to `w_max` (1.5 rad/s); `v = v0 * max(0.5, 1 − |e|)` so it keeps moving forward.
- Cart limit: no further turning beyond `gamma_max` (60°); full stop beyond `gamma_stop` (100°).
- Defaults now `v = 0.05`, `kp = 1.5`, `kd = 0`, `sign = +1`.

**Second runs** (all effectively with the defaults, see section 4): **follows the line well**, but at
crossroads it either stopped (all sensors bright) or picked a random branch (the centroid of two
branches lies between them).

### 7. Crossroads: edge following (`control_line.py`)

- `analyse_line(values)` returns the state (`line` / `crossing` = all bright / `no line`), the centroid,
  the outer **left edge** (6.5 = beyond the sensor) and the outer **right edge** (−0.5).
- New parameter `mode`: `center` | `left` | `right`. In `left` mode the left edge is held at
  `3 + half_width`, so at a fork the robot takes the **left** branch; `right` mode the right branch.
  (This is what `line.left` / `line.right` in the message and the template action `('left', 20, 0.202)`
  are meant for.)
- All sensors bright (crossing): drive straight across for at most `cross_dist` (0.06 m), then stop.
- Subscribes to `path_actions` (for the later path-planning task): action `(name, tag_id, distance)`
  switches the mode to `name` (`left` / `right` / `straight` / `stop`) after `distance` m past tag `tag_id`.
- Debug print: 7 raw values, mode, e, gamma, fd, v, w, state.
- Checked on the robot without driving: compiles, `analyse_line` gives the expected results for
  centred / Y-split / crossing / floor readings, `--ros-args -p mode:=left` is picked up.
  **Not yet driven over a crossroads.**

Parameters of `control_line`: `v` (0.05), `kp` (1.5), `kd` (0.0), `w_max` (1.5), `sign` (1.0),
`gamma_max` (60.0), `gamma_stop` (100.0), `mode` (center), `half_width` (1.45), `cross_dist` (0.06), `debug`.

### Status

| Item | State |
|---|---|
| Odometry (corrected cart model) | simulation OK, real robot not re-tested |
| Line following, plain line | **works on the robot** (v = 0.05, kp = 1.5) |
| Stop when off the line | **works** |
| Crossroads (`mode` left/right/center) | implemented, not driven yet |
| `control_point_odom` + cart limit | simulation OK, real robot not tested |
| NFC tags (`tag_reader` + `tag_beep`) | not tested today |

### Open items / next session
1. Drive crossroads with `--ros-args -p mode:=left`, `mode:=right`, `mode:=center`. If it stops in a
   crossing, raise `cross_dist`; if it wobbles in edge mode, lower `kp`.
2. Raise `v` to 0.1 → 0.15, retune `kp` / `kd`.
3. Tags: `tag_reader` (robot) + `tag_beep` (PC), check every tag beeps and `control_line` prints it.
4. Cart turned **left** by hand → `gamma` must be **positive** (odometry and both cart limits rely on it).
5. `control_point_odom --ros-args -p x_ref:=0.5`, then `0.3 0.3`, then a goal behind (`-0.3 0.0`).
6. Later task: implement `planning.py` (`find_path`, `generate_actions`), then `control_line` follows
   `path_actions` automatically.

---

## 2026-11-17 – Network fix, cart-angle sign, first point-control run on the robot

### 1. Robot not reachable from the PC (Zenoh)
ROS now uses `rmw_zenoh_cpp`. The PC's router is connected to the lab router `10.8.134.137`, but the
robot's nodes weren't, so teleop/RViz on the PC never reached `/klemen/agv`.
**Fix:** enabled `export ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/10.8.134.137:7447"]'` in the
robot's `~/ros/setup.bash`. Every robot terminal must `source ~/ros/setup.bash` again.
The `WARN ... Unable to connect to any locator ... [::1]` lines at startup are harmless.

### 2. Cart angle had the wrong sign
Teleop `j` (`w > 0`) turned the cart and `gamma` went 0 → −111°. ROS convention and both controllers
need `gamma` to increase with `w > 0` (counter-clockwise). The first day's 360° test showed the same.
**Fix:** new parameter `heading_sign`, default **−1.0** in `agv.py`. Verified: `j` → `gamma` +65°.
Consequences of the old sign: wrong body rotation in odometry on curves, `control_point_odom`
steered the cart away from the goal, and the cart limits in both controllers were reversed.
(The wheel scale still checks out: wheels predicted 105° of cart rotation, the encoder measured 112°.)

### 3. `control_point_odom` on the robot
Goal `x_ref = 0.5, y_ref = 0.0` (swivel-joint position; at the start the joint is already at x = 0.121):
straight, heading within ±1°, slowed down over the last 10 cm, `Goal reached ... (error 2.0 cm)` =
stops at `tol`.

### 4. Circling at the goal, fixed
Goal `0.3 / 0.3`: the robot reached the goal, overshot by a few mm (2.2 cm away, just outside `tol`),
the goal was then behind the cart (`alpha` = 171°) and it drove a full ~25 cm circle to come back,
because the cart limit (~75°) doesn't allow turning on the spot.
**Fix:** new parameter `capture` (0.05 m): if the goal is behind the cart (`cos(alpha) < 0`) and closer
than `capture`, the goal counts as reached.

### 5. Point control measured on the floor (goal 20 cm forward, 10 cm right of the pivot)
`x_ref = 0.32, y_ref = -0.10`: smooth right arc, no circling.

| | forward | right |
|---|---|---|
| odometry (pivot) | 18.2 cm | 9.1 cm |
| tape measure | 16–20 cm | 10–12 cm |

→ odometry and controller agree with reality within ~2 cm. An earlier left run (73° cart angle)
differed by ~10 cm sideways, probably measured at the cart front instead of the pivot. Not re-checked.

Note: `x_ref`/`y_ref` are for the **swivel joint**, which starts at x = D = 0.121 m.

### 6. Line following at crossroads, `mode:=left`
~82 cm of line with forks, never lost the line, took the left branches. In one sharp curve the
cart reached the 60° limit for ~1.5 s, crept forward and caught the line again.
`mode:=right`: works too (user check on the track, log not saved).

### 6b. NFC tags
`tag_reader` (robot) + `tag_beep` (PC): beeps and IDs arrive on the PC, each tag once per pass.
IDs read: 584182905652 (= tag 17), 584183561018 (= tag 16), **584185199377 = not in `MTAG`**: in
`world.py` it is only a comment next to tag 16 (`# Alternative tag`), so `control_line` prints `-> None`
for it. Matters for path planning (actions are triggered by tag ids). Ask the lab assistant whether
it belongs to node 16, then add `584185199377: 16,` to `MTAG`.

### 7. Control to a pose (intermediate-point method from the lectures)
New parameter `phi_ref` (deg) in `control_point_odom`: an intermediate point is put `r` behind the goal
along `phi_ref`; drive to it, switch to the goal when closer than `ip_tol` (0.04 m), the last stretch
is then straight in the direction `phi_ref`.
- Simulation: the cart arrives aligned, but the body lags (it only lines up after driving a few D
  straight): r = 0.15 → body error up to 52°, 0.25 → 27°, 0.35 → 11°. Default **r = 0.30**.
- Robot, `x_ref=0.6 y_ref=0.2 phi_ref=0` (side step): pivot measured 48 cm forward / 23 cm left
  (goal 48 / 20), body ~7° at the end.
- Robot, `x_ref=0.5 y_ref=0.3 phi_ref=90`: straight to (0.5, 0), 90° left turn, straight to the goal.
  Error 2 cm, cart heading 90.9°, body 78.5° (−11.5°, matches the simulation).
- **Gotcha:** restart `agv` before every run. One run started from the end pose of the previous one,
  so the intermediate point was behind the robot → big loop, body 68° instead of 90°.

### 8. Sequence of points
New parameter `points` = `[x1, y1, x2, y2, ...]`: the robot drives through all points without stopping
(switches at `ip_tol`, full speed) and stops at the last one. Can be combined with `phi_ref`.
Simulation of `[0.42, 0.15, 0.72, -0.15]` (left, then right): P1 passed at 3.9 cm, goal 2 cm,
max cart angle 45°.
Robot, same points: diagonal left (cart heading +25…+30°, geometry +27°), passed P1 at 3.9 cm without
stopping, turned right (cart −49° max), diagonal to P2 (−42…−48°, geometry −45°), stopped 2.0 cm before
P2: pivot 59 cm forward / 14 cm right of the start (goal 60 / 15, odometry).

### 9. PC `~/ros/setup.bash` was overwritten
At 14:49 the PC's `~/ros/setup.bash` was overwritten with a robot log (probably saved into the wrong
file in the editor), so new PC terminals had no ROS settings. Restored (same as the robot's file, but
`ZENOH_CONFIG_OVERRIDE` stays commented out: the PC runs its own router connected to the lab).

### 10. Ground truth from the lab camera, calibration tool
The camera system `ams_vision` publishes the real pose of every robot on `/tf`:
`world → marker_13 → klemen/marker → klemen/base`. `klemen/base` is the **rear axle** (`base → front` =
0.121 m = our D), i.e. the same point as our odometry `(x, y, phi)`.
New tool `tools/odom_calib.py` (run on the PC):
- `record run1.csv`: records odom, line (`fd`, `gamma`) and the camera pose while driving; Ctrl+C →
- `analyse run1.csv`: re-integrates the odometry with a distance scale `s`, cart-angle zero `delta`
  and `D`, fits them to the camera path (least squares), prints errors before/after, suggests
  `ticks_per_m` / `heading_offset` / `joint_dist`, saves a plot `run1.png`.
- Validated on synthetic data: recovers an injected +5 % distance error (fit 1.048) and +3° cart
  zero (fit +3.02°), error 160 cm → < 1 cm.
- **Real run `tools/run1.csv`** (teleop, 1.24 m, straight → 90° turn → straight, 30 s, plot `run1.png`):

  | | final position error | final heading error |
  |---|---|---|
  | current parameters | 27.2 cm | −28.1° |
  | fitted, D fixed | 0.2 cm | +1.8° |

  → distance is correct (scale 0.9965 → ticks_per_m 111 590, i.e. 0.35 %), the error is the
  **cart-angle zero: +3.1°** (`heading_offset` 4660 → **4731**). With the old zero, odometry thinks the
  robot turns slightly right on every straight. 3° is not visible by eye, so the Nov 3 measurement
  (cart straightened by hand) missed it. Free fit gives D = 0.13 (only mm better, conflicts with the
  ruler) → keep D = 0.1207.
  First attempt by pushing the robot by hand recorded 0 samples (`agv` was not running); pushing is
  not suitable anyway (powered motors make the wheels skid).
  **To do:** verify `heading_offset:=4731` on a second, different run before changing the default.
- **`tools/run2.csv` is INVALID:** two `agv` nodes were running at the same time (the old one was still
  running in another terminal). Signs: odometry moved 0.78 m while `fd` stayed 0, `fd` went backwards
  714×, odometry jumped back to (0, 0, 0). Two agv processes also share the serial port, so the robot
  itself behaves erratically. The tool now warns during recording if more than one node publishes
  `/klemen/odom` and rejects recordings where `fd` or the odometry jumps.
- **`tools/run2.csv`, second attempt** (overwrote the invalid one; one agv, presumably started with
  `heading_offset:=4731`, 59 s, 5.3 m forward + 0.6 m reversing):
  - Reversing at the start: camera saw a 109° turn, odometry 45°. When reversing, the body pushes the
    cart and the cart wheels slide sideways; the model does not hold (controllers never reverse).
    → The tool now uses only the longest **forward** stretch (here 2.0 m, t = 16–33 s).
  - Driving forward, heading changes of odometry and camera match within 2–3° (e.g. +101°/+101°,
    +154°/+151°, −73°/−75°).
  - Fit on the forward stretch: error 24 cm → 1.0 cm; suggests `heading_offset` 4731 − 29 = **4702**
    (if agv ran with 4731), distance scale 0.9925 (0.75 %). Free fits of both runs: 4705 and 4704.
- The tool now asks the running agv for its parameters at the start of a recording
  (`<csv>.meta.json`) and computes the suggestion relative to them; for old recordings pass the
  offset used: `analyse run2.csv 4731`.
- User confirmed run 2 was started with `heading_offset:=4731` (saved in `tools/run2.meta.json`).

  | | D fixed (0.1207) | free fit |
  |---|---|---|
  | run 1 (agv used 4660) | 4731 | 4705 |
  | run 2 (agv used 4731) | 4702 | 4704 |

  → **default `heading_offset` in `agv.py` changed 4660 → 4705.** Distance (`ticks_per_m` 111 200)
  and D (0.1207) unchanged.
- **Run 3 = verification** (`tools/run3.csv/png`): new default 4705, no parameters, forward only,
  1.8 m with a left and a right curve (loop), 68 s:

  | | run 1 (old 4660) | run 3 (new 4705) |
  |---|---|---|
  | position error max | 27.3 cm | **2.7 cm** |
  | position error final | 27.2 cm | **0.8 cm** |
  | heading error final | −28° | **+5°** |

  Suggestions from run 3: 4692 (D fixed) / 4705 (free fit) → **4705 confirmed**.
  Distance scale in the three runs 0.9965 / 0.9925 / 0.988 → `ticks_per_m` maybe ~112 000 instead of
  111 200 (< 1 cm per m, near the noise) → left unchanged.

**Summary of the odometry calibration:** `ticks_per_m` 111 200, `heading_offset` **4705**,
`heading_sign` −1, D 0.1207 m. Odometry vs camera: < 3 cm over 1.8 m of forward driving with curves.
Not valid when reversing (cart slides sideways).

### 11. Repo
`vaje-pdf/` (lab PDFs) added to the repo. `AMS__P_.pdf` is 50.7 MB: GitHub warns above 50 MB but
accepts up to 100 MB. Keep the repo private (course material).

### 12. Camera report of the real end position
`odom_calib.py analyse` now also prints where the **pivot** really ended up in the robot's start frame
(camera vs odometry). Run 3: camera +19.8 / −33.6 cm, odometry +19.5 / −33.3 cm (0.4 cm apart).
Use it to measure the controllers instead of a tape measure (record while the controller drives).

### Status at the end of the day

| Item | State |
|---|---|
| Odometry | **calibrated against the camera**: < 3 cm over 1.8 m (forward driving) |
| Point control (`control_point_odom`) | works, stops 2 cm before the goal, no circling |
| Pose control (`phi_ref`, intermediate point) | works, cart heading ~1°, body ~10° short (r = 0.30) |
| Sequence of points (`points`) | works (left/right zigzag) |
| Line following, plain + crossroads left/right | works |
| NFC tags | work; tag 584185199377 not in `MTAG` |
| Networking (Zenoh) | robot connected to the lab router |

All point/pose runs on the robot were done **before** the cart-zero fix (4660 → 4705); they were
measured by odometry and tape only.

### Open items / next session
1. Re-run the point / pose / zigzag tests with the camera recording (`goal1..3.csv`) to get real end
   positions with the calibrated odometry:
   point `x_ref 0.32 y_ref -0.10` (expect +20 / −10 cm), pose `0.5 0.3 90°` (+38 / +30 cm, body 90°),
   points `[0.42, 0.15, 0.72, -0.15]` (+60 / −15 cm).
2. Ask the lab assistant about tag 584185199377 (not in `MTAG`, comment says "alternative tag" of 16).
3. Next task: path planning (`planning.py`: `find_path`, `generate_actions`); `control_line` already
   listens to `path_actions`.
4. Optional: `ticks_per_m` ≈ 112 000 (all three camera runs slightly short, < 1 %).

---

## 2026-11-24 – Task 3 (path planning), on the lab PC without the robot

A* implemented in `planning.py` (`find_path` + `generate_actions`). The lab PC copy is in
`Local_PC_AGV/` (its `agv.py`, `control_line.py`, `control_point_odom.py` are older than `src/`).
- Same path lengths as Dijkstra for all 3969 start/goal pairs. Example 2 → 12: `[2, 3, 112, 12]`,
  `[('left', 3, 0.217), ('right', 112, 0.375), ('right', 12, 0.437)]`.
- **Explanation for the defence** (pseudocode, worked example, why it is optimal, likely questions):
  `Local_PC_AGV/ASTAR_NOTES.md`.
- Animation: `Local_PC_AGV/astar_animation.html` (open in a browser).
- Good tutorial: https://www.redblobgames.com/pathfinding/a-star/introduction.html

### Open items
1. Extend `control_line.py` to execute `/path_actions` (left/right edge per action, NFC tag ids for
   tags 1–20, `line.distance` for virtual tags 101+).
2. Copy `planning.py` into `src/` once tested.

---

## 2026-12-01 – Task 3: path following in `control_line` (simulation, no robot)

Branch `machine` (= `agv` + PC work). `planning.py` copied into `src/`.

### 1. Actions and how `control_line` executes them
Action `(name, next_tag, dist)` = "follow the `name` side of the line from the current tag to
`next_tag`, which is `dist` m ahead". The side is set right at the tag, so the robot takes the right
branch at the split after it.
- Real tag (1–20) reached = its NFC chip is read (`MTAG` maps chip number → tag). If the chip is not read
  `tag_miss` (0.10 m) after its planned position, continue by distance and print a warning.
- Virtual tag (101+) reached = `fd − fd_at_previous_tag ≥ dist`.
- Last tag reached → stop, print `GOAL tag X reached`, wait for a new path. In the display: right-click
  the goal tag as the new start, left-click a new goal.
- Unexpected tag (not the next one and not already passed) → stop: the robot is off the planned path.
- New parameters: `wait_path` (default true: stand still until a path arrives; false = Task 2
  behaviour), `tag_miss`.
- Fixed: the old code compared the action tag with the raw chip number, so it never matched.

### 2. Simulation
`sim_path_agv.py` = fake `agv` + `tag_reader`: distance from `cmd_vel`, line always centred, chip
numbers of the real tags on the path. No geometry (it assumes the right branch is always taken).
`sim.bash` = local-only ROS (Fast DDS, localhost, domain 77, namespace `/simtest`).
Test (v = 0.3): 2 → 12 (`3` NFC, `112` distance, `12` NFC, stop), then 12 → 19 (`127`, `136` distance,
`19` NFC, stop), then 19 → 20 with chip 20 not read (`miss_tag:=20`): continued by distance, stopped. OK.

### 3. Robot test (same day): cart-angle zero moved by ~130°
How it was run: robot `agv`, `tag_reader`, `front`; PC (normal robot terminals, NOT `sim.bash`)
`python3 -m amsagv.control_line`, `path_planning`, `display` from `~/AGV-lab/src/amsagv`
(`ros2 run` on the PC still starts the old code in `~/ros/src`).
- First: nothing moved, because `agv`/`tag_reader` on the robot were not started (`/klemen/line` had
  no publisher). `control_line` only drives when line messages arrive.
- Then: still no motion, `control_line` printed `CART FOLDED (|gamma|>100)` with the cart straight.
  The robot log (`~/.ros/log/<date>-klemen-*/launch.log`, `agv` prints `enc: ... H=...`) showed
  **H ≈ 1749 with the cart straight**, but `agv` assumes `heading_offset` 4705 (17 Nov, camera) →
  straight read as +130°. 3 Nov 4660 and 17 Nov 4705 agreed within 2°, so this is a real shift
  (sensor magnet/coupling slipped, or cart/electronics swapped?). **Tell the lab assistant.**
- Fix for now: `ros2 run amsagv agv --ros-args -p heading_offset:=1749` → gamma 0.0° straight.
  `ros2 run` also shows the `enc:` line on screen (`ros2 launch` only writes it to the log).
- **Gotcha:** the old launch was still running → two `agv` on the serial port → `SerialException:
  device reports readiness to read but returned no data (... multiple access on port?)`, and line
  messages alternating gamma 0 / +130. Stop the launch (Ctrl+C or `pkill -f lib/amsagv/`) first.
- For Task 3 the cart angle is only used by the safety limits (60°/100°) in `control_line`; `fd`
  (wheel distance) does not depend on it. For odometry tasks redo the camera calibration
  (`tools/odom_calib.py`).
- After that: **first real path runs work** (NFC tags, virtual tags by distance, stop at the goal).

### 4. Wrong start clicks, early stop, speed
- Right-click = start (sends nothing), left-click = goal (sends start + goal). Clicking the goal first
  sends a path from the OLD start → wrong actions for where the robot really is.
- Path 104 → 1 (one action, left, 1.91 m, goal = NFC tag 1) stopped ~0.4 m before tag 1. Most likely
  the robot stood ~0.5 m behind 104 (≈ at tag 5): chip 1 not read by 1.91 + `tag_miss` → "NFC missed"
  → goal by distance, too early.
- Fixes (simulated with new `sim_path_agv -p start_offset:=…`):
  - `control_line`: for the final real goal tag, keep looking for its chip up to
    `max(tag_miss, goal_miss · dist)` (`goal_miss` 0.25 → 0.48 m on 1.91 m). Offset 0.4 → reached by NFC
    at 2.315 m; offset 0.6 → stops with the warning; 2 → 12 unchanged. Intermediate tags stay 0.10 m.
  - `display`: after a valid path, the goal becomes the next start (status bar `next start: tag X`);
    next time only left-click the goal. Right-click only after moving the robot by hand.
- Speed: default `v` 0.05 → **0.10 m/s**. `tag_reader` polls at 100 Hz (fine up to ~0.3 m/s); the limit
  is turning on tight curves (R ≈ 0.1 m needs 1.0 rad/s at 0.1 m/s, `w_max` 1.5) → ~0.15 m/s max.
- Centring: line logs of 17 Nov (`line.txt`, `line_right.txt` on the robot) through `analyse_line`:
  tape width ≈ 2.9 spacings (p25–p75 2.8–3.1), splits 3.5–6. Line centre median 3.10 / 2.93
  (ideal 3.00) → edge following already drives in the middle (~1 mm); it only leaves the middle at
  splits, on purpose. NFC misses are therefore more likely the chip/reader than the line position.
- Careful: 137 → 142 and 132 → 143 (dotted in the map) have **no tape**; `control_line` stops there.

### Open items
1. Robot: confirm `heading_offset` 1749 is stable after several runs → set it as the default in
   `agv.py` on the robot; lab assistant about the shifted cart sensor.
2. Robot: test `goal_miss` and the display "next start", v = 0.10 and 0.15; note which tags are missed.
3. The tape-less links 137 → 142 / 132 → 143: avoid them in the planner or drive them straight by distance.
4. Merge `machine` into `main` when it works on the robot.

---

## 2026-12-08 – Task 4 (localisation, EKF), review of all tasks for the hand-in

### 1. Task 4: EKF with odometry + virtual GPS (`localisation_gps.py`)
From `ams-lab-task4.pdf`: prediction with the odometry model (input `dd`, `γ`), correction with the
virtual GPS of the lab camera (ArUco marker on the body). Details and equations: `docs/HOW_IT_WORKS.md`.
- `agv.py` now also publishes `dd` (front-cart distance of the step) in `odom.twist.twist.linear.x`
  (required by the PDF). **The robot needs this version of `agv.py`.**
- Measured: `/klemen/gps` 2.0 Hz, robot standing still: std 0.106 m (x) / 0.092 m (y), range 0.41 m.
  Static TF `klemen/base → klemen/marker`: x = 0.030 m → M = 0.030 m.
- `σγ`: 2° per step → filter trusts odometry too much, rejects the GPS, diverges (simulation);
  sweep 2–30°: 15° best (0.037 m RMS with 0.5° cart bias, 0.069 m with 2°). Outlier gate χ² 13.8 with
  recovery after 3 rejections in a row.
- Start pose: after 0.5 m, fit of the odometry marker path to the GPS points (or `phi_init`).
- Tests: `tools/ekf_offline_test.py` (Jacobians vs numeric 1e-11; 12 m drive: odometry 5.6 m RMS, GPS
  0.22 m, EKF 0.07 m); ROS node with fake `/odom` + `/gps` (isolated): init after 0.55 m, then
  0.041 m RMS, heading 4°. **Not yet run on the robot.**
- Rviz config (`world.rviz`): added `GPS` (PointStamped) and `Estimate` (Odometry with covariance).

### 2. Review for the hand-in
- Clean build of the repository (`colcon build` in an empty workspace): both packages build, all 16
  `ros2 run amsagv …` programs start (`sim_path_agv` added to `setup.py`). All modules compile;
  pyflakes: no errors.
- Removed `Local_PC_AGV/` (old copy of the package); the A* notes and animation are now in `docs/`.
- New `README.md` (how to build and run each task) and `docs/HOW_IT_WORKS.md` (all algorithms).
- Not done / optional: `control_point.py` (control in the world frame) is still the template;
  `localisation.py` (localisation with NFC tags) is still the template (the PDF uses `localisation_gps`).

### Open items
1. Robot: update `~/ros` to this version (new `agv.py`), check the cart zero (`gamma` ≈ 0 with the
   cart straight, else `heading_offset:=H`), then run Task 4 and compare `/estimate` with the camera.
2. Robot: re-check tasks 1–3 once before the presentation (README commands).

## 2026-12-15: robot update, odometry check, control panel, EKF on the robot

### 1. Setup
- Pushed `machine` (Task 4 + hand-in review). Robot `~/ros` switched from its old local `main`
  (= `origin/agv`, contained in `machine`) to `machine`, rebuilt. PC: `~/AGV-lab` built, so
  `ros2 run` uses it after `source ~/AGV-lab/install/setup.bash` (`~/ros/src` on the PC is old code).
- Cart zero: `H` = 1747 with the cart straight → `heading_offset` **1749 confirmed** (same as 1 Dec).
- New `STARTUP.md`: startup checklist (terminals, robot update, cart zero, commands, common problems).

### 2. Odometry while following the line (camera = truth, `tools/odom_calib.py`)
| run | driven | end error | max error | heading at the end |
|---|---|---|---|---|
| `tools/line2_first.csv` | 0.84 m, 150° curve | 1.0 cm | 2.0 cm | 1.9° |
| `tools/line2.csv` | 2.7 m, U-turn | 4.2 cm | 8.2 cm | 10.5° |
Fitted parameters differ by < 1.2 % / 0.2°: no recalibration needed. (`line1.csv` invalid: `agv`
restarted during the recording.) Gotcha: after every `agv` restart redo *2D Pose Estimate*, otherwise
Rviz draws the odometry from the old start pose (looks like a huge error, it is not).

### 3. Control panel `panel.sh` (`tools/agv_panel.py`)
One window instead of ~8 terminals: robot programs over ssh (key via `ssh-copy-id`), PC programs,
logs in tabs, live `gamma`/`H`/topic rates, STOP button, keyboard driving, recordings in `recordings/`.
Prevents today's mistakes: one controller at a time, `localisation_gps` and `set_odom_frame` stop each
other (both set `world → odom`), restart `agv` = odometry 0. `panel.sh` also undoes the VS Code snap
variables (Qt `display` crashed: GLib-GIO-ERROR "antialiasing").

### 4. EKF on the robot
- First try broken by the setup: `agv` restarted while `localisation_gps` collected its start-pose
  points (mixed odometry from before/after → wrong heading), and `set_odom_frame` ran too.
  Fix: `localisation_gps` clears the start-pose points when the odometry jumps (> 0.2 m).
- Then: estimate on the GPS points and on the camera pose while following the line; picking the robot
  up and putting it elsewhere is corrected within 1–2.4 s (outlier recovery).
- **Marker covered:** estimate went wrong. Bag `recordings/ekf_cover_154625` (not in git, 60 MB):
  while the camera does not see the marker, `/gps` (node `gps`) keeps publishing the LAST seen position
  + noise at 2 Hz, with the old camera time stamp (37.8 s covered → stamps 37.8 s old; normally 0.06 s).
  The EKF rejected them 3×, then the recovery accepted them → estimate pulled back to where the cover
  went on (0.77 m). **Fix:** ignore GPS points older than `gps_max_age` 0.5 s → odometry only while
  covered. Replay of the whole run (8.5 min): error just after the 38 s cover 1.04 m → **0.07 m**;
  95 % of the time < 5 cm; odometry alone 2.0 m. GPS noise today: std ~0.04 m (vs 0.1 on 8 Dec).
- Not yet tested on the robot.

### 5. Line following: tight U-turns
The robot stopped for good in tight curves (`no line`: the line leaves the 7 sensors on the inside).
New in `control_line`: when the line is lost, stand still and turn the cart towards the side where it
was seen last (1 rad/s, max 1.5 s, max cart angle 80°), then continue. Normal following unchanged
(simulation); **not yet tested on the robot** (the simulation cannot make a U-turn).

### Open items (next session)
1. Restart `localisation_gps` and `control_line` (new code), repeat the cover test and a U-turn.
2. Re-check point/pose/points (tab 2) and Task 3 (tab 3) with the panel before the presentation.

## 2026-12-22: point/pose re-test, pose and tight-curve fixes, defence checklist

### 1. Point / pose with the panel (camera recordings in `recordings/`, not in git)
- Point x 0.5 y 0.2: joint 37.2 cm forward / 19.8 cm left by the camera (expected 38 / 20). ✔
- "Pose did a 360": **Restart (odom = 0) was not pressed** between runs, so the goals were measured
  from the first start (run 2 started where run 1 ended, run 3 already stood on its goal → loop).
  The controller did what it was told. Rule: Restart before every point/pose run.
- Pose x 0.5 y 0 φ 180 (old method): position 2 cm, but body 20° and cart 64° off. Cause: after the
  U-turn at the intermediate point the robot is ~25 cm to the side and aimed at the goal POINT, so it
  arrived at an angle. **Fix:** last stretch follows the line through the goal (aim 10 cm ahead on it),
  intermediate distance r = 0.4–0.7 m growing with the turn. Simulation of the node: 180° → 2°,
  90° → 1–3°. Robot: 90° good (needs more room); 180° 1.4 cm, 6.5° by the camera, of which ~4° is
  odometry drift in the tight U-turn.

### 2. Tight curve above tag 111 (mode left, towards tag 2): still stopped
Recording: cart went to 80° and stayed, line not found. Map (`meshes/ground.png`, 1 mm/px): that curve
has a **7.5 cm radius**; following it needs a cart angle of ~60° = exactly the old limit. Two problems:
at the limit `ω = 0` let the body catch up and the cart angle shrink (turns less where it must turn
most), and at 0.1 m/s the needed cart rate (1.3 rad/s) needs the line at the sensor edge. The 15 Dec
search (turn the cart on the spot) moves the sensor very little: it is only 2 cm in front of the
joint (`vaje-pdf/magv.pdf`: 7 sensors over 30.4 mm, 19.7 mm in front of the joint).
**Fix** (simulated with the sensor geometry, then the real `control_line` node against a fake robot on
that curve): limit 80° and HOLD the angle at the limit, slow down with `cos γ`, w_max 2 rad/s, line
lost → turn the cart, then creep 2 cm/s on the tightest arc. Old: stops in the curve with the cart at
82° (as the robot); new: passes 36/36 variations, also a 6.5 cm curve, cart ≤ 85°. Straight driving
unchanged. **Not yet tested on the robot.**

### 3. `docs/DEFENSE.md`
Per lab requirement: what the PDF asked, code, how to show it with the panel, expected numbers, what to
say, status. Suggested 15-minute demo order.

### 4. Tight curve: solved on the robot (c29e70e)
The 22 Dec 15:09 run (camera recording) still stopped: the cart reached 82°, the robot crept only 11 cm
in 10 s (speed `v·v_min·cos γ` ≈ 1 cm/s, at which the motors barely move), the body had already turned
to the exit direction (east) but the cart was held at 80° (sensor pointing north), and the creep search
(10 cm) ran out. **Fix:** minimum speed `v_floor` 3 cm/s while on the line, creep at 3 cm/s, and a last
search step that swings the cart back past straight to the other limit before stopping.
Robot 15:19: **passed**; the line was lost ~1.6 s at the tightest point (log: 79 × `creeping left`),
found again by the creep, the swing-back was not needed. Bag of the run: `recordings/uturn_151115`
(not in git).

### 5. Panel / EKF additions
- The panel saves the output of every program to `recordings/logs/<date>/<time>_<program>.log`.
- `localisation_gps` parameter `use_gps` (panel tab 4 checkbox): false = prediction only (odometry),
  to compare with the full EKF. Odometry only drifts (expected), the EKF stays on the robot.

### 6. Task 3 with the panel
First run stopped: the display was clicked again while driving (paths 19→119, 119→19, 19→119 within
6 s); the controller restarted at "go to virtual tag 141" although the robot had already passed it,
then read tag 20 → `Unexpected tag` → STOP. **Fix (608c147):** a tag that is further along the path
skips the actions before it. Second run: goals 15, 8 and 12 in a row, all reached. Chips 18, 17, 16
were read 2–8 cm after the 10 cm miss margin (map distance vs measured distance), so they show as
"NFC missed"; the distance fallback handled it. **All four tasks now work on the robot.**
