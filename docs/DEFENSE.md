# Defence checklist: what to show, how, and what to say

One section per lab requirement: **what the PDF asked**, **where it is in the code**, **how to show
it** with the panel, **what you should see** (numbers we measured), **how to explain it** in a few
sentences, and **status**. Equations and longer answers: `HOW_IT_WORKS.md`. A*: `ASTAR_NOTES.md`.

Tick the boxes while you rehearse. ☐ = do it once before the defence.

---

## 0. Setup (every session, about 3 minutes)

1. ☐ Front cart **straight**, robot on the floor/track, camera sees it (cyan robot in RViz).
2. ☐ `~/AGV-lab/panel.sh` → **Check robot** (branch `machine`, no `amsagv` program running there).
3. ☐ **▶ agv** → top line `gamma ≈ 0°`. If not: cart straight → **Cart is straight: use current H**.
4. ☐ Top line: `odom 50 Hz`, `gps 2.0 Hz`. Tab 1 → **▶ RViz**.
5. Rules that prevent most problems:
   - **Restart (odom = 0)** before every point/pose run and before starting `localisation_gps`.
   - After every `agv` restart: in RViz untick + tick *Odometry*, then *2D Pose Estimate* (Task 1).
   - **STOP ROBOT / Esc** stops the controller and sends zero speed.

A code change needs **no rebuild**: stop that program and start it again (its button). Only the
panel itself needs closing + `panel.sh` again, and `agv.py` changes need a `git pull` on the robot.

---

## Task 1: odometry

**PDF asked:** implement odometry in `agv.py` (encoders `L`, `R`, cart angle `H` → `x, y, φ`),
publish `/odom` (`frame odom`, `child agv`, pose) and `/line` (`heading = γ`, `distance = fd`);
check it in RViz with `set_odom_frame` + *2D Pose Estimate*; drive with the keyboard.

**Code:** `agv.py`, `handle_timer` (50 Hz).

**Show:**
1. ☐ Tab 1 → **▶ set_odom_frame**. RViz: *2D Pose Estimate* on the cyan robot.
2. ☐ Drive with the keys `i` (forward), `j`/`l` (turn), `k` (stop): the red odometry arrows follow
   the cyan robot (= camera, the truth).
3. ☐ Optional proof: tab 1 **▶ recording**, drive 1–2 m with curves, stop the recording → it prints
   odometry vs camera.

**Expect:** < 3 cm over 1.8 m (17 Nov); line following 1.0 cm over 0.84 m, 4.2 cm over 2.7 m
(15 Dec). Turning on the spot drifts more.

**Explain:** The front cart has the driven wheels; their mean distance `dd` moves the swivel joint in
the cart direction. Along the body that moves the rear axle (`dd·cos γ`), across the body it turns the
body (`dφ = dd·sin γ / D`). Integrated with the midpoint angle. Calibrated against the lab camera
(`ticks_per_m`, cart zero `heading_offset`).

**Q:** *Why does it drift?* Small errors (wheel slip, cart zero) are summed up; D is small, so 1° of
cart-angle error ≈ 8.5° heading error per metre. That is why Task 4 adds GPS.

**Status:** ✔ robot + camera (17 Nov, 15 Dec).

---

## Task 2a: line following (+ crossroads, NFC tags)

**PDF asked:** `control_line.py`, `handle_line`: follow the line from `/line` (sensor values /
edges), command `/cmd_vel` (`v_s`, `ω_s`); NFC tags with `tag_reader` + `tag_beep`.

**Code:** `control_line.py`, `analyse_line` + `handle_line`.

**Show:**
1. ☐ Robot on a line. Tab 2: mode **left**, v 0.10 → **Follow the line**. At a fork it takes the
   left branch. ☐ Same with **right**.
2. ☐ The tight curve above tag 111 (mode **left**, towards tag 2): the `control_line` tab may print
   `line lost -> creeping left ...` for ~1–2 s, then it finds the line and continues.
   (Every program's output is also saved in `recordings/logs/<date>/`.)
3. ☐ NFC: tab Robot **▶ tag_reader** → the tags appear in its tab when driving over them.

**Expect:** stays on the line, takes the chosen branch; at a crossing (all sensors bright) drives
straight ≤ 6 cm.

**Explain:** 7 brightness sensors. Threshold = (min + max)/2 → centroid of the bright sensors (centre
mode) or the outer left/right edge minus half the tape width (left/right mode → at a split the edge
belongs to one branch, so the robot takes that branch). Error `e ∈ [−1, 1]` → `ω = kp·e`, speed
`v = max(3 cm/s, v0·(1 − |e|)·cos γ)` (slower in sharp curves, but never below 3 cm/s: slower than
that the real motors stall). Tight curves (7.5 cm radius need a ~60° cart angle): the cart may turn up
to 80° and the angle is held there so the body follows around the tightest arc; line lost → turn the
cart towards where the line was last seen, then creep forward slowly on the tightest arc; still not
found → swing the cart back to the other side (sweeps the sensor in front of the joint), then stop.

*Why was the U-turn so hard?* The sensor is only 2 cm in front of the swivel joint, the curve has a
7.5 cm radius (needs ~60° cart angle, 96° for a full 180° at that radius). The earlier versions failed
because the speed dropped to ~1 cm/s in the curve (motors barely move) and the search ran out.

**Status:** ✔ robot (17 Nov, 15 Dec). ✔ **Tight curve above tag 111 on the robot (22 Dec, c29e70e)**:
line lost for ~1.6 s at the tightest point, found again by the creep search. ☐ Repeat 2–3× from
different starts.

---

## Task 2b: control to a point, a pose, a sequence of points

**PDF asked:** `control_point_odom.py`, `handle_odometry`: drive to a reference point / pose using
`/odom` (`x, y, φ` and `γ` in `position.z`).

**Code:** `control_point_odom.py`.

**Show** (**Restart (odom = 0)** before EACH run, the coordinates are from where the robot stands):
1. ☐ Point: tab 2, x 0.5, y 0.2, φ empty → **Drive to point / pose**.
2. ☐ Pose: x 0.5, y 0.3, φ 90. ☐ Pose: x 0.5, y 0.0, φ 180 (needs ~1.3 m free in front).
3. ☐ Points: **Drive through points** (0.42, 0.15, 0.72, −0.15).
4. ☐ Recording on for each run: the printout says where the camera saw the robot end.

**Expect:** `Goal reached ... (error ~2 cm)`. The point that arrives is the **swivel joint**, which
starts 12 cm in front of the rear axle (x 0.5, y 0.2 → joint moves 38 cm forward, 20 cm left;
measured 37.2 / 19.8 cm by the camera on 22 Dec). Pose: body heading within a few degrees.

**Explain:** We control the cart (it has the wheels): the joint position and the cart heading
`θ = φ + γ`. Bearing error `α` to the target → `ω = kw·α`, `v = kv·d·cos α` (drive only when facing
the target, slow down near it). Pose = an intermediate point r behind the goal along the wanted
heading (r = 0.4–0.7 m, larger for bigger turns), then the last stretch along the line through the
goal (aim 10 cm ahead on it) so the robot arrives with the right heading. The robot cannot turn on
the spot, so it must arrive already pointing the right way.

**Q:** *Why the detour for x 0.5, y 0, φ 90?* It must arrive moving left at a point straight ahead,
so it comes in from the right side. *Why does it stop 2 cm early?* Tolerance `tol` = 2 cm.

**Status:** ✔ robot, 22 Dec with the new final approach: 90° good (needs more room), 180° 1.4 cm and
6.5° (camera; before 20°). Of the 6.5°, ~4° is odometry drift in the tight U-turn (cart at 75°), the
controller itself ends 2° off by odometry: without GPS the robot cannot know its heading better.

---

## Task 3: path planning (A*) and path following

**PDF asked:** `planning.py`: shortest path (Dijkstra / A*) from the start tag to the goal tag
(`path_planning` + `display`: right click = start, left click = goal), publish `path_tags` and
`path_actions`; extend `control_line.py` to follow the actions using the NFC tags.

**Code:** `planning.py` (`find_path`, `generate_actions`), `control_line.py` (`handle_tag`,
`handle_actions`).

**Show:**
1. ☐ Robot on the line just before a start tag. Tab 3 → **Start Task 3**.
2. ☐ In `display`: **right click** the start tag, then **left click** the goal tag. The path is drawn,
   the robot drives it and stops: `GOAL tag X reached`.
3. ☐ Left click a new goal → it continues from there (the goal became the new start).
4. ☐ Offline (no robot): `cd src/amsagv && python3 -m amsagv.planning` (2 → 12) and
   `docs/astar_animation.html` in a browser.

**Expect:** 2 → 12: `[2, 3, 112, 12]`, actions `[('left', 3, 0.217), ('right', 112, 0.375),
('right', 12, 0.437)]`.

**Explain:** The map is a directed graph (tags = nodes, line pieces = edges with their length).
A*: open list sorted by `f = g + h` (g = distance so far, h = straight-line distance to the goal);
take the best, move it to the closed list, update its neighbours if a shorter way was found. h never
overestimates → the first time the goal is taken, the path is the shortest (checked = Dijkstra for all
63 × 63 pairs). Actions = for each edge the side of the line to follow (left/right decides the branch
at the next split), the next tag and the distance. Real tags (1–20) are confirmed by the NFC chip,
virtual tags (101+) by the travelled distance.

**Q:** *A* vs Dijkstra?* Same result, A* expands fewer nodes because h steers it towards the goal.
*Chip not read?* Assumed passed 10 cm after its planned position (goal: 25 % of the last distance).

**Status:** ✔ robot (1 Dec). ✔ **Panel, 22 Dec (608c147): three goals in a row (→ 15 → 8 → 12), all
reached.** Several chips (18, 17, 16) were read 2–8 cm after the 10 cm `tag_miss` margin, so the log
shows `NFC tag X not detected, assuming it was passed` and the chip read a moment later is ignored;
harmless (the fallback is exactly for this), but expect those lines. Don't click in the display while
the robot drives: every click re-plans. (A later tag of the path is now accepted: it skips ahead.)

*Why are chips "missed"?* The tag distances come from the map; the measured distance (front-cart
encoder) along curves is a bit different, so the robot sometimes reaches the planned distance + 10 cm
just before the chip. Then it continues by distance; the result is the same path.

---

## Task 4: localisation, EKF with odometry + virtual GPS

**PDF asked:** `agv.py` also publishes `Δd` (`twist.linear.x`); `localisation_gps`: Extended Kalman
Filter, prediction with the odometry model (input `Δd, γ`, noise Q), correction with the virtual GPS
(sensor in the middle of the ArUco marker, M in front of the rear axle, noise R).

**Code:** `localisation_gps.py` (class `Ekf`: `predict`, `correct`), `agv.py`.

**Show:**
1. ☐ **Restart (odom = 0)** → tab 4 **▶ localisation_gps** (it stops `set_odom_frame` itself) →
   RViz: tick *Estimate* → tab 2 **Follow the line**.
2. ☐ After ~0.5 m: `>>> EKF initialised` in the `localisation_gps` tab. Estimate (green) stays on the
   GPS dots and the cyan robot.
3. ☐ **Cover the marker** with paper while it drives: tab says `GPS is old ... -> odometry only`, the
   estimate keeps following the line; uncover → `GPS is current again`.
4. ☐ **Pick the robot up and put it elsewhere**: the estimate jumps back onto it within 1–2 s.
5. ☐ **Odometry only for comparison:** untick *use GPS* in tab 4 before ▶ (the start pose still
   comes from the GPS fit, or give `phi_init`): the estimate drifts away from the robot.
6. ☐ Offline: `python3 tools/ekf_offline_test.py` (Jacobians, simulated drive).

**Expect:** 95 % of the time < 5 cm from the camera (replay of the 15 Dec run); after a 38 s cover
0.07 m; odometry alone over the same run 2 m.

**Explain:** State `x, y, φ`. **Prediction** (50 Hz): the odometry model moves the estimate,
`P = A P Aᵀ + F Q Fᵀ` (uncertainty grows while driving). **Correction** (GPS, 2 Hz): predicted marker
position `h(x)`, gain `K = P Cᵀ (C P Cᵀ + R)⁻¹`, `x += K (z − h)`, P shrinks. It is *extended* because
the models are nonlinear (sin/cos) → linearised with the Jacobians A, F, C at the current estimate.
R from the measured GPS noise; Q: distance noise ∝ Δd, cart-angle noise 15° (tuned). Start pose:
fit of the first 0.5 m of odometry onto the GPS points. Outliers: χ² gate; 3 rejections in a row →
the estimate must be wrong → accept and enlarge P (that is the pick-up case).

**Q:** *Why is odometry only so bad?* Odometry integrates small errors (wheel slip, wheel diameter,
cart-angle offset); a heading error of a few degrees grows into a position error proportional to the
distance driven, and nothing corrects it (P only grows). Over the 15 Dec run: 2 m off, the EKF 5 cm.
That is exactly why the GPS correction is needed; the GPS alone is noisy (±4 cm) and slow (2 Hz),
odometry alone drifts: the EKF combines both.

**Q:** *Is skipping old GPS points still a Kalman filter?* Yes: the two steps are independent;
without a valid measurement only the prediction runs (P grows), the next valid point gets a big K.
The lab GPS repeats the last seen position while the marker is covered, with the old time stamp
(the PDF: stamp = time of measurement) → points older than 0.5 s are skipped.
*Why is the estimate smoother than the GPS?* Odometry is precise over short distances; GPS only
corrects the slow drift.

**Status:** ✔ robot (15 Dec: following the line, pick-up). ✔ **Cover fix live (22 Dec): 34 s odometry
only while following the line, corrections back on when uncovered.**

---

## Suggested order for the live demo (~15 min)

1. Setup (section 0), show the panel: one window, robot programs over ssh.
2. Task 1: drive with the keys, odometry arrows on the robot.
3. Task 2a: follow the line left / right at a fork.
4. Task 2b: Restart → point → Restart → pose 90°.
5. Task 3: right click start, left click goal, robot drives to it; second goal.
6. Task 4: Restart → localisation → follow the line → cover the marker → pick up and move.

## Still to test before the defence

- ✔ Tight curve / U-turn with **Follow the line** (22 Dec, c29e70e). ☐ Repeat a few times.
- ✔ EKF with the marker covered (live, 22 Dec: 34 s cover while following the line).
- ✔ Task 3 with the panel (22 Dec: 3 goals in a row).
