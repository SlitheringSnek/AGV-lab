#!/usr/bin/env python3
'''Odometry check and calibration against the lab camera (ground truth).

The lab camera system (ams_vision) publishes the real pose of every robot on /tf:
    world -> marker_13 -> klemen/marker -> klemen/base
`klemen/base` is the middle of the rear axle, the same point as our odometry (x, y, phi).

RECORD (on the PC, while agv runs on the robot and you drive with teleop/controllers):
    source ~/ros/setup.bash
    python3 odom_calib.py record run1.csv          # Ctrl+C to stop -> analysis runs automatically
ANALYSE an existing recording again:
    python3 odom_calib.py analyse run1.csv

The analysis re-integrates the odometry from the recorded cart distance (line.distance) and cart
angle (line.heading) with corrected parameters and fits them to the camera trajectory:
    s      scale of the travelled distance  -> new ticks_per_m = ticks_per_m / s
    delta  zero offset of the cart angle    -> new heading_offset = heading_offset + delta*8192/(2*pi)
                                               (valid for heading_sign = -1, the default in agv.py)
    D      rear axle -> swivel joint        -> new joint_dist
It prints the errors before/after and saves a plot <csv>.png.
Drive a mix of straight lines and LEFT and RIGHT curves (a figure eight is ideal), 1-3 m in total.
'''
import sys
import csv
import time
from math import atan2, sin, cos, pi, degrees

NS = 'klemen'
TICKS_PER_M = 111200.0
HEADING_OFFSET = 4660
HEADING_TICKS_PER_RAD = 8192.0 / (2.0 * pi)
D0 = 0.1207



def wrap(a):
    return (a + pi) % (2.0 * pi) - pi



def record(path):
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    import tf2_ros
    from nav_msgs.msg import Odometry
    from amsagv_msgs.msg import LineStamped

    rclpy.init()
    node = Node('odom_calib_recorder')
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
    line = {'fd': None, 'gamma': None}
    rows = []
    status = {'last_print': 0.0, 'cam_missing': 0}

    def handle_line(msg):
        line['fd'] = msg.line.distance
        line['gamma'] = msg.line.heading

    def handle_odom(msg):
        if line['fd'] is None:
            return
        q = msg.pose.pose.orientation
        ox, oy = msg.pose.pose.position.x, msg.pose.pose.position.y
        ophi = 2.0 * atan2(q.z, q.w)
        try:
            t = buf.lookup_transform('world', f'{NS}/base', Time())
        except tf2_ros.TransformException:
            status['cam_missing'] += 1
            return
        age = (node.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
        if age > 0.3: # Camera lost the marker -> skip
            status['cam_missing'] += 1
            return
        tr = t.transform
        cx, cy = tr.translation.x, tr.translation.y
        cphi = 2.0 * atan2(tr.rotation.z, tr.rotation.w)
        now = time.time()
        rows.append([now, ox, oy, ophi, line['gamma'], line['fd'], cx, cy, cphi])
        if now - status['last_print'] > 1.0:
            status['last_print'] = now
            npub = node.count_publishers(f'/{NS}/odom')
            if npub > 1:
                print(f'!!! {npub} nodes publish /{NS}/odom - more than one agv is running. '
                      'Stop all of them, start ONE agv and record again.')
            print(f'{len(rows):5d} samples | odom x={ox:+.3f} y={oy:+.3f} | camera x={cx:.3f} y={cy:.3f} '
                  f'phi={degrees(cphi):+6.1f} | fd={line["fd"]:.3f} | camera missing: {status["cam_missing"]}')

    node.create_subscription(LineStamped, f'/{NS}/line', handle_line, qos)
    node.create_subscription(Odometry, f'/{NS}/odom', handle_odom, qos)
    print(f'Recording to {path}. Drive the robot (straight + left and right curves). Ctrl+C to stop.')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'odom_x', 'odom_y', 'odom_phi', 'gamma', 'fd', 'cam_x', 'cam_y', 'cam_phi'])
        w.writerows(rows)
    print(f'Saved {len(rows)} samples to {path}')
    if len(rows) > 20:
        analyse(path)



def integrate(data, s=1.0, delta=0.0, D=D0):
    '''Re-integrate the odometry (same model as agv.py) starting at the first camera pose.'''
    import numpy as np
    n = len(data['fd'])
    x, y, phi = data['cam_x'][0], data['cam_y'][0], data['cam_phi'][0]
    out = np.zeros((n, 3))
    out[0] = x, y, phi
    for k in range(1, n):
        ds_s = s * (data['fd'][k] - data['fd'][k-1])
        g = data['gamma'][k] + delta
        ds = ds_s * cos(g)
        dphi = ds_s * sin(g) / D
        x += ds * cos(phi + dphi / 2.0)
        y += ds * sin(phi + dphi / 2.0)
        phi = wrap(phi + dphi)
        out[k] = x, y, phi
    return out



def errors(data, est):
    import numpy as np
    dp = np.hypot(est[:, 0] - data['cam_x'], est[:, 1] - data['cam_y'])
    dh = np.array([wrap(a - b) for a, b in zip(est[:, 2], data['cam_phi'])])
    return dp, dh



def analyse(path):
    import numpy as np
    from scipy.optimize import least_squares

    with open(path) as f:
        r = list(csv.DictReader(f))
    data = {k: np.array([float(row[k]) for row in r]) for k in r[0]}
    n = len(r)
    # Path length over every 10th sample (camera noise would inflate it on every sample)
    length = float(np.sum(np.hypot(np.diff(data['cam_x'][::10]), np.diff(data['cam_y'][::10]))))
    print(f'\n=== {path}: {n} samples, {data["t"][-1]-data["t"][0]:.1f} s, '
          f'camera path length {length:.2f} m, cart travelled {data["fd"][-1]-data["fd"][0]:.2f} m')
    if length < 0.3:
        print('Path too short for a calibration (drive at least 1 m).')
    # Sanity check: fd must never decrease noticeably and odometry must not jump. Both happen when
    # agv was restarted during the recording or two agv nodes were running at the same time.
    back = int(np.sum(np.diff(data['fd']) < -0.005))
    jumps = int(np.sum(np.hypot(np.diff(data['odom_x']), np.diff(data['odom_y'])) > 0.05))
    if back or jumps:
        print(f'!!! INVALID RECORDING: cart distance went backwards {back}x, odometry jumped {jumps}x.\n'
              '    agv was restarted during the recording, or two agv nodes were running.\n'
              '    The numbers below are meaningless - record again with exactly ONE agv.')

    def report(name, est):
        dp, dh = errors(data, est)
        print(f'{name:28s} position error: final {dp[-1]*100:5.1f} cm, mean {dp.mean()*100:5.1f} cm, '
              f'max {dp.max()*100:5.1f} cm | heading error: final {degrees(dh[-1]):+6.1f}°, '
              f'max {degrees(abs(dh).max()):5.1f}°')

    est0 = integrate(data)
    report('current parameters', est0)

    # Fit s (distance scale), delta (cart-angle zero) and D to the camera trajectory
    step = max(1, n // 400) # Subsample the residuals for speed

    def residuals(p):
        est = integrate(data, *p)
        dp_x = est[::step, 0] - data['cam_x'][::step]
        dp_y = est[::step, 1] - data['cam_y'][::step]
        dh = np.array([wrap(a - b) for a, b in zip(est[::step, 2], data['cam_phi'][::step])]) * 0.05
        return np.concatenate([dp_x, dp_y, dh])

    sol = least_squares(residuals, [1.0, 0.0, D0], bounds=([0.7, -0.35, 0.08], [1.3, 0.35, 0.18]))
    s, delta, D = sol.x
    est1 = integrate(data, s, delta, D)
    report('fitted parameters', est1)

    # Also fit with D fixed (D is measured with a ruler, so this is the more robust option)
    sol2 = least_squares(lambda p: residuals([p[0], p[1], D0]), [1.0, 0.0],
                         bounds=([0.7, -0.35], [1.3, 0.35]))
    s2, delta2 = sol2.x
    est2 = integrate(data, s2, delta2, D0)
    report('fitted, D fixed at 0.1207', est2)

    print('\nSuggested agv parameters (D fixed - recommended unless the free fit is much better):')
    print(f'  ticks_per_m    = {TICKS_PER_M / s2:9.0f}   (now {TICKS_PER_M:.0f}, distance scale {s2:.4f})')
    print(f'  heading_offset = {HEADING_OFFSET + delta2 * HEADING_TICKS_PER_RAD:9.0f}   '
          f'(now {HEADING_OFFSET}, cart-angle zero {degrees(delta2):+.2f}°)')
    print('Free fit (D too):')
    print(f'  ticks_per_m = {TICKS_PER_M / s:.0f}, heading_offset = '
          f'{HEADING_OFFSET + delta * HEADING_TICKS_PER_RAD:.0f}, joint_dist = {D:.4f}')
    print('Use them as: ros2 run amsagv agv --ros-args -p ticks_per_m:=<..> -p heading_offset:=<..>')
    print('Check the suggestion on a SECOND recording before changing the defaults in agv.py.')

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(12, 5.5))
        ax[0].plot(data['cam_x'], data['cam_y'], 'k-', lw=2.5, label='camera (truth)')
        ax[0].plot(est0[:, 0], est0[:, 1], 'r--', label='odometry, current parameters')
        ax[0].plot(est2[:, 0], est2[:, 1], 'b-', label='odometry, fitted (D fixed)')
        ax[0].plot(data['cam_x'][0], data['cam_y'][0], 'go', label='start')
        ax[0].set_aspect('equal'); ax[0].grid(True); ax[0].legend(); ax[0].set_xlabel('x [m]'); ax[0].set_ylabel('y [m]')
        ax[0].set_title('Path in the world frame')
        tt = data['t'] - data['t'][0]
        ax[1].plot(tt, errors(data, est0)[0] * 100, 'r--', label='current')
        ax[1].plot(tt, errors(data, est2)[0] * 100, 'b-', label='fitted (D fixed)')
        ax[1].grid(True); ax[1].legend(); ax[1].set_xlabel('t [s]'); ax[1].set_ylabel('position error [cm]')
        ax[1].set_title('Odometry error vs camera')
        fig.tight_layout()
        fig.savefig(path.rsplit('.', 1)[0] + '.png', dpi=110)
        print(f'Plot saved: {path.rsplit(".", 1)[0]}.png')
    except Exception as e:
        print(f'(no plot: {e})')



if __name__ == '__main__':
    if len(sys.argv) != 3 or sys.argv[1] not in ('record', 'analyse'):
        print(__doc__)
        sys.exit(1)
    record(sys.argv[2]) if sys.argv[1] == 'record' else analyse(sys.argv[2])
