# How it works: the algorithms of tasks 1-4

For the presentation. Each section: the idea, the equations, where it is in the code, the design
decisions, and questions we may get. Code paths are in `src/amsagv/amsagv/`.

## The robot (geometry used everywhere)

- The **front cart** has the two driven wheels (differential drive, encoders `L`, `R`); the **body** is
  pulled by the cart through a swivel joint and has two passive rear wheels.
- `γ` (gamma) = angle of the cart relative to the body, from the absolute cart encoder `H`
  (8192 counts per turn, `γ = −(H − heading_offset)·2π/8192`, + = cart turned left).
- `D = 0.1207 m` = rear axle → swivel joint. `(x, y, φ)` = pose of the **middle of the rear axle**.
- Calibration (lab camera, `tools/odom_calib.py`, 17 Nov): `ticks_per_m = 111 200`, cart zero
  `heading_offset` (4705, but it moved to 1749 on 1 Dec, so it is checked before every session).

## Task 1: odometry (`agv.py`, `handle_timer`, 50 Hz)

```
dsL = −ΔL / ticks_per_m,  dsR = ΔR / ticks_per_m      (left encoder counts down when driving forward)
dd  = (dsL + dsR) / 2                                  distance of the cart (swivel joint) in this step
ds  = dd·cos γ                                         distance of the rear axle along the body
dφ  = dd·sin γ / D                                     rotation of the body
x  += ds·cos(φ + dφ/2),  y += ds·sin(φ + dφ/2),  φ += dφ   (midpoint / 2nd-order Runge-Kutta)
```
Why: the joint moves with speed `v_s` in the cart direction `φ + γ`. Its component along the body
moves the rear axle (`v_s cos γ`), the component across the body turns the body about the rear axle
(`v_s sin γ / D`). Published: `/odom` (pose, `γ` in `pose.position.z`, `dd` in `twist.linear.x`) and
`/line` (sensor values, `γ`, total distance `fd`).

Questions: *Why the midpoint angle?* Exact for a constant-curvature step up to 2nd order, smaller
drift than Euler. *Why does odometry drift?* Errors in `ticks_per_m`, in the cart zero and wheel slip
are integrated; 1° error in `γ` gives ~8.5° heading error per metre because D is small. *Verified?*
Against the lab camera: < 3 cm error over 1.8 m of driving with curves.

## Task 2a: line following (`control_line.py`)

1. `analyse_line(values)`: 7 sensors (index 0 = right, 6 = left), tape bright (~170), floor dark (~40).
   Threshold = (min + max)/2. Gives the **centroid** of the bright sensors and the outer **left** and
   **right edge** (interpolated between the last bright and the first dark sensor). All bright =
   crossing, no contrast and dark = no line.
2. Position to follow: `center` → centroid; `left` → left edge − `half_width` (1.45 sensor spacings,
   half the measured tape width); `right` → right edge + `half_width`. On a plain line all three are
   the middle of the tape (checked on logged data: ~1 mm). At a split the left/right edge belongs to
   one branch only, so the robot **takes that branch**.
3. Error `e = (pos − 3)/3 ∈ [−1, 1]`, PD control `ω = kp·e + kd·ė` (kp = 1.5), limited to 2 rad/s;
   speed `v = v0·max(0.3, 1 − |e|)·max(0.3, cos γ)` (slower in sharp curves, but never stopping).
4. Safety: all bright (crossing) → straight for at most 6 cm; cart angle > 100° → stop (the cart would
   fold and push the body backwards).
5. **Tight curves** (the track has 90° curves with a 7.5 cm radius; following one needs a cart angle of
   ~60°, see the sensor geometry in `vaje-pdf/magv.pdf`: 7 sensors over 30 mm, 2 cm in front of the
   swivel joint):
   - cart-angle limit 80°; at the limit the angle is **held** (`ω = v·sin γ / D − kg·excess`, the body
     follows the cart around the tightest arc). Before (limit 60°, `ω = 0` at the limit) the body caught
     up, the cart angle got smaller and the robot turned less exactly where it had to turn most;
   - line lost: turn the cart towards the side where the line was seen last, then creep forward
     (2 cm/s) on the tightest arc until the sensor finds it again (max 3 s / 10 cm, then stop).
   - Simulation of that curve with the sensor geometry (2026-12-22): old controller stops in the curve
     with the cart at ~82° (like the robot: 80°), new one passes 36/36 variations (speed 0.10/0.15,
     delay, sensor position ±5 mm, left/center/right), also a 6.5 cm curve.

## Task 2b: control to a point / pose (`control_point_odom.py`)

- We control the **cart** (it has the wheels): point `(xc, yc)` = swivel joint
  `= (x + D cos φ, y + D sin φ)`, heading `θ = φ + γ`.
- Distance `d` and bearing error `α = atan2(Δy, Δx) − θ` to the target.
- `ω_s = kw·α`, `v_s = min(kv·d·max(0, cos α), v_max)`: turn towards the target, drive only when
  roughly facing it.
- **Pose** (point + heading): an intermediate point `r` behind the goal along the wanted heading
  φ_ref; drive there, then along the line through the goal (the body lines up behind the cart).
  - r grows with the turn needed at the goal: `r = 0.40 + 0.30·|Δ|/180°` (Δ = φ_ref − direction of
    arrival), so 0.40 m for no turn, 0.55 m for 90°, 0.70 m for 180°. A big turn leaves the robot
    ~25 cm to the side (cart limit 70° → turning circle), and it needs room to straighten out.
  - Last stretch: aim at a point 10 cm **ahead on the line** through the goal (not at the goal point
    itself), stop when the goal is reached along the line. So the robot arrives along the line, i.e.
    with the right heading.
  - Why (2026-12-22): with r = 0.30 and aiming at the goal point, a 180° pose ended with the body 20°
    and the cart 64° off (robot + camera); simulation of the old method 29° / 75°, new method 2° / 0.5°
    (90°: 1–3°).
- **Sequence of points**: switch to the next point within 4 cm, without stopping.
- "Passed" rule: goal behind the cart and closer than 5 cm counts as reached (no circling back).
- Cart limit 70°: instead of turning further, creep forward and hold γ (`ω = v sin γ / D − kg·excess`).

## Task 3: path planning and path following

**A\*** (`planning.py`, `find_path`): see [`ASTAR_NOTES.md`](ASTAR_NOTES.md) (pseudocode, worked
example, why it is optimal). Map = `tag_map` in `graph_gen.py`: directed graph, edge = (left / right /
straight next tag, length along the line). Heuristic = straight-line distance to the goal
(admissible and consistent → shortest path). Checked: same lengths as Dijkstra for all 63 × 63 pairs.

**Actions** (`generate_actions`): one per edge, `(side, next tag, distance)`, e.g. 2 → 12:
`[('left', 3, 0.217), ('right', 112, 0.375), ('right', 12, 0.437)]`.

**Path following** (`control_line.py`):
- At each tag the side of the line is switched to the action's side → the right branch is taken at
  the split after the tag.
- Real tags (1–20, NFC chip) are reached when the chip is read (`MTAG`: chip number → tag); this also
  corrects the position. Virtual tags (101+, no chip) are reached by the travelled distance `fd`
  since the previous tag.
- Chip not read: an intermediate tag is assumed passed 10 cm after its planned position; the **goal**
  tag gets 25 % of the last distance (a start a bit behind the start tag must not stop it early).
- Goal reached → stop and wait; the display uses the goal as the next start. An unexpected tag →
  stop (robot not on the planned path).

Questions: *Why not time-based?* Speed changes in curves; distance from the encoders is exact to ~1 %.
*What if the start position is wrong?* Virtual-tag decisions shift by the same amount; the next real
tag corrects it. *Tape-less links* 137 → 142 and 132 → 143: the line follower cannot drive them.

## Task 4: localisation with an Extended Kalman Filter (`localisation_gps.py`)

State `x = [x, y, φ]` (rear axle, world frame); input `u = [dd, γ]` from `/odom`; measurement
`z = [x_m, y_m]` from the virtual GPS `/gps` (lab camera, ArUco marker on the body, 2 Hz).

**Prediction** (every `/odom`, 50 Hz), odometry model with noise `w = [w_dd, w_γ]`:
```
x⁻ = x + dd cos γ cos φ,  y⁻ = y + dd cos γ sin φ,  φ⁻ = φ + dd sin γ / D
A = ∂f/∂x = [[1, 0, −dd cos γ sin φ], [0, 1, dd cos γ cos φ], [0, 0, 1]]
F = ∂f/∂w = [[cos γ cos φ, −dd sin γ cos φ], [cos γ sin φ, −dd sin γ sin φ], [sin γ / D, dd cos γ / D]]
P⁻ = A P Aᵀ + F Q Fᵀ,   Q = diag((0.02·dd)², (15°)²)
```
**Correction** (every `/gps`), sensor M = 0.030 m in front of the rear axle (static TF base → marker):
```
h(x) = [x + M cos φ, y + M sin φ],   C = ∂h/∂x = [[1, 0, −M sin φ], [0, 1, M cos φ]],   R = diag(0.1², 0.1²)
K = P⁻ Cᵀ (C P⁻ Cᵀ + R)⁻¹,   x = x⁻ + K (z − h(x⁻)),   P = P⁻ − K C P⁻
```
Design decisions:
- **R** measured: the robot standing still, 32 GPS points: std 0.106 / 0.092 m, 2 Hz.
- **Q**: distance noise proportional to `dd` (no growth when standing). `σγ = 15°` per step is not the
  sensor accuracy (~1°): it lets the heading uncertainty grow as fast as real heading errors (cart
  zero, slip). With 2° the filter trusted odometry too much, rejected the GPS and diverged
  (simulation); 15° gives 0.04–0.07 m with 0.5–2° cart-angle bias.
- **Outliers**: GPS points with Mahalanobis distance² > 13.8 (χ², 2 DOF, 0.1 %) are rejected; after 3
  rejections in a row the estimate itself must be wrong, so the point is accepted and P enlarged.
- **Old GPS points are ignored** (measured 2026-12-15): when the camera does not see the marker
  (covered, edge of the image) the lab GPS keeps sending the **last seen** position (+ noise) at 2 Hz,
  with the time stamp of that old camera image. Points older than 0.5 s are skipped, so the filter
  runs on the prediction only (P grows) until the marker is seen again. Before this, the frozen points
  were rejected 3×, then accepted by the recovery rule and pulled the estimate back to where the
  marker was covered (0.77 m error). Replay of the recorded run: error after a 38 s cover 1.04 m → 0.07 m.
- **Start**: the world heading is unknown at the start. After 0.5 m of driving the odometry path of the
  marker is fitted to the GPS points (rotation + translation, least squares) → start pose; or
  `phi_init` is given.
- Also published: TF `world → odom` (so odometry is drawn at the estimated place in Rviz).

Results (`tools/ekf_offline_test.py`, 12 m drive, odometry with 1 % distance and 2° cart-angle error):
odometry alone 5.6 m RMS, raw GPS 0.22 m, **EKF 0.07 m** (max 0.12 m), heading 12°. Jacobians match
numerical derivatives (1e-11). Through ROS with fake odom/GPS: 0.04 m RMS after start-up.

Questions: *Why EKF and not KF?* Motion and measurement models are nonlinear (sin/cos of φ, γ);
the EKF linearises them at the current estimate (A, F, C). *What does K do?* Weighs GPS against the
prediction: large P (uncertain prediction) or small R → trust GPS more. *Why is the estimate smoother
than the GPS?* Between GPS points (0.5 s) odometry is accurate over short distances; the GPS only
corrects the slow drift. *What if the GPS stops?* Prediction continues (pure odometry), P grows.
*Is skipping GPS points still a Kalman filter?* Yes: the KF has two independent steps, prediction and
correction. Without a valid measurement only the prediction is done (standard for missing data); the
uncertainty P grows and the next valid GPS point gets a large K. The χ² gate is the standard
validation gate of the KF (reject measurements that are impossible given P and R).
