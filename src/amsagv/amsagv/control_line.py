#!/usr/bin/python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.executors import ExternalShutdownException
from amsagv.ams import Node, qos_cmd, qos_sensor, qos_event, qos_actions
from geometry_msgs.msg import Twist
from amsagv_msgs.msg import LineStamped, TagStamped, TagsStamped, ActionsStamped
from math import sin, cos, radians, degrees, copysign
from amsagv.world import MTAG

# Tags with an NFC chip (1-20). Virtual tags (101+) have no chip and are reached by distance.
REAL_TAGS = set(MTAG.values())


# Line-sensor geometry: 7 sensors, index 0 = right side, index 6 = left side, 3 = middle.
# The tape is bright (~160-190), the floor dark (~25-55).
MID = 3.0
MIN_CONTRAST = 80   # same thresholds as find_line_edges()
ALL_BRIGHT = 150

NO_LINE, CROSSING, LINE = 'no line', 'crossing', 'line'



def analyse_line(values):
    '''Analyse the raw line-sensor values.

    Returns (state, centre, left_edge, right_edge), positions in sensor-index units (0..6):
      state = LINE     - line found; centre = centroid of the bright sensors,
                         left_edge = outer edge of the left-most bright patch (6.5 = beyond the sensor),
                         right_edge = outer edge of the right-most bright patch (-0.5 = beyond the sensor)
      state = CROSSING - all sensors bright (crossroads / wide patch)
      state = NO_LINE  - all sensors dark
    '''
    values = [float(v) for v in values]
    vmin, vmax = min(values), max(values)
    if vmax - vmin <= MIN_CONTRAST:
        return (CROSSING if vmax > ALL_BRIGHT else NO_LINE), None, None, None

    thr = (vmin + vmax) / 2.0
    bright = [i for i, v in enumerate(values) if v > thr]

    weights = [max(0.0, v - thr) for v in values]
    centre = sum(i * w for i, w in enumerate(weights)) / sum(weights)

    i = bright[-1] # Left edge: interpolate between the last bright and the next dark sensor
    left_edge = 6.5 if i == 6 else i + (values[i] - thr) / (values[i] - values[i + 1])
    j = bright[0]  # Right edge
    right_edge = -0.5 if j == 0 else j - (values[j] - thr) / (values[j] - values[j - 1])

    return LINE, centre, left_edge, right_edge



def main():
    tag = None
    e_prev = 0.0     # Previous line-position error
    was_lost = True
    fd = 0.0         # Travelled distance (from the line message)
    cross_start = None # fd where the crossing (all bright) started
    mode = None      # 'center', 'left' or 'right' (set from the parameter below)
    actions = []     # Remaining path actions: [(name, next_tag, distance to next_tag)], from path_planning
    path = []        # Tags of the current path (from path_tags)
    passed = []      # Tags of the current path that are already reached (incl. the start tag)
    seg_start = 0.0  # fd at the tag where the current action started
    last_side = 0    # Side where the line was seen last: +1 left, -1 right, 0 middle (for the search)
    lost_steps = 0   # Sensor messages since the line was lost (50 Hz)
    crept = 0.0      # Distance driven while searching for the lost line, m



    def set_mode(name):
        nonlocal mode, v_stop
        name = name.lower()
        if name in ('straight', 'center', 'centre'):
            mode = 'center'
        elif name in ('left', 'right'):
            mode = name
        elif name == 'stop':
            v_stop = True
        else:
            print(f'Unknown action "{name}", keeping mode {mode}')
            return
        print(f'>>> mode = {mode}{" (STOP)" if v_stop else ""}')



    # Path following: an action (name, next_tag, dist) means "follow the `name` side of the line
    # from the current tag to next_tag, which is dist metres ahead". The side is chosen right at the
    # tag, so the robot takes the correct branch at the split that follows the tag.
    def next_action():
        name, nxt, dist = actions[0]
        set_mode(name)
        how = 'NFC' if nxt in REAL_TAGS else 'distance'
        print(f'>>> follow the {mode} side to tag {nxt} ({dist:.3f} m, detected by {how})')

    def tag_reached(at, how):
        '''The tag of the current action was reached at travelled distance `at`.'''
        nonlocal seg_start, v_stop
        name, nxt, dist = actions.pop(0)
        passed.append(nxt)
        print(f'>>> tag {nxt} reached by {how} after {at - seg_start:.3f} m (planned {dist:.3f} m)')
        seg_start = at
        if actions:
            next_action()
        else:
            v_stop = True
            print(f'>>> GOAL tag {nxt} reached. Waiting for a new path (select {nxt} as the new start).')



    # Handle line sensor
    def handle_line(msg):
        nonlocal e_prev, was_lost, fd, cross_start, last_side, lost_steps, crept

        fd = msg.line.distance
        gamma = msg.line.heading # Front-cart angle w.r.t. the body (+ = left)

        # Path following: virtual tags (no NFC chip) are reached by the travelled distance. Real tags
        # are reached in handle_tag; if a chip is not detected, continue by distance after tag_miss.
        # For the goal tag keep looking longer (goal_miss * dist), so that a start position that is a
        # bit off does not stop the robot before the goal.
        if actions and not v_stop:
            name, nxt, dist = actions[0]
            miss = param_tag_miss if len(actions) > 1 else max(param_tag_miss, param_goal_miss * dist)
            if nxt not in REAL_TAGS and fd - seg_start >= dist:
                tag_reached(seg_start + dist, 'distance')
            elif nxt in REAL_TAGS and fd - seg_start >= dist + miss:
                print(f'!!! NFC tag {nxt} not detected, assuming it was passed')
                tag_reached(seg_start + dist, 'distance (NFC missed)')

        state, centre, left_edge, right_edge = analyse_line(msg.line.values)

        status = state
        e = None
        if state == LINE:
            cross_start = None
            if mode == 'left':
                pos = left_edge - param_half_width   # keep the left edge half a line width left of the middle
            elif mode == 'right':
                pos = right_edge + param_half_width
            else:
                pos = centre
            e = param_sign * (pos - MID) / MID      # [-1, 1], + = line on the left
            lost_steps = 0
            crept = 0.0
            last_side = 1 if e > 0.05 else (-1 if e < -0.05 else 0)
        elif state == CROSSING:
            # Whole sensor on tape: drive straight across, for at most cross_dist
            if cross_start is None:
                cross_start = fd
            if fd - cross_start < param_cross_dist:
                e = 0.0
                status = f'crossing {100*(fd - cross_start):.0f} cm'
            else:
                status = 'crossing too long -> stop'
        else:
            cross_start = None

        if e is None and state == NO_LINE and not v_stop and last_side != 0 and \
                lost_steps < param_search_time * 50.0 and crept < param_search_dist:
            # Line lost in a tight curve: it left the sensor on the inside of the curve. First turn
            # the cart on the spot (v = 0) towards the side where the line was seen last. The sensor is
            # only 2 cm in front of the swivel joint, so that moves it little: once the cart is at the
            # angle limit, creep forward on the tightest arc (cart angle held) until the line is found.
            # Give up after search_time or search_dist of creeping.
            lost_steps += 1
            side = 'left' if last_side > 0 else 'right'
            if abs(gamma) < param_gamma_max or last_side * gamma < 0.0:
                v, w = 0.0, last_side * param_w_search
                status = f'line lost -> turning the cart {side} {lost_steps / 50.0:.2f} s'
            else:
                v = param_search_v
                w = v * sin(gamma) / param_d - param_kg * (gamma - copysign(param_gamma_max, gamma))
                crept += v / 50.0
                status = f'line lost -> creeping {side} on the tightest arc {100 * crept:.0f} cm'
            was_lost = True
        elif e is None and state == NO_LINE and not v_stop and last_side != 0 and \
                last_side * gamma > -param_gamma_max and lost_steps < (param_search_time + 4.0) * 50.0:
            # Still not found (robot 22 Dec: the body had already turned, the line was now on the
            # other side of the sensor): swing the cart back past straight to the other limit, so the
            # sensor sweeps the whole area in front of the joint
            lost_steps += 1
            v, w = 0.0, -last_side * param_w_search
            status = f'line lost -> swinging the cart back {degrees(gamma):.0f} deg'
            was_lost = True
        elif e is None or v_stop:
            # Off the line (or stop action): stop
            v, w = 0.0, 0.0
            was_lost = True
            if v_stop:
                status = 'STOP action'
        else:
            if was_lost:
                e_prev = e # no derivative kick when the line is (re)acquired
                was_lost = False

            # PD controller of the angular velocity: turn the cart towards the line
            de = (e - e_prev) * 50.0 # Sensor messages come at 50 Hz
            w = param_kp * e + param_kd * de
            w = max(-param_w_max, min(param_w_max, w))
            # Slow down in sharp curves (line far from the centre, or cart turned far), but keep
            # moving forward, otherwise the cart only spins in place. In the tightest curves of the
            # track (radius 7.5 cm, needs a 60 deg cart angle) the cart must turn ~1.3 rad/s at 0.1 m/s,
            # which the P controller only reaches with the line at the edge of the sensor -> slower.
            # Not slower than v_floor: at ~1 cm/s the real motors hardly move (robot 22 Dec)
            v = max(param_v_floor, param_v * (1.0 - abs(e)) * cos(gamma))

            # Cart-angle limit: never turn the cart further than gamma_max, otherwise it
            # folds and the robot drives backwards
            if abs(gamma) > param_gamma_stop:
                v, w = 0.0, 0.0
                status = f'CART FOLDED (|gamma|>{degrees(param_gamma_stop):.0f}) -> stop, straighten it'
            elif abs(gamma) > param_gamma_max and w * gamma > 0.0:
                # At the cart-angle limit: hold the angle (the body follows the cart around the
                # tightest arc). Before, w = 0 here: then the body caught up and the cart angle got
                # SMALLER, i.e. the robot turned less exactly where it had to turn most.
                #   d(gamma)/dt = w - v*sin(gamma)/D  ->  w = v*sin(gamma)/D - kg*(excess)
                w = v * sin(gamma) / param_d - param_kg * (gamma - copysign(param_gamma_max, gamma))
                status += ', gamma limit'
            e_prev = e

        if actions and not v_stop:
            status += f' | to tag {actions[0][1]}: {fd - seg_start:.3f}/{actions[0][2]:.3f} m'
        elif not actions and v_stop:
            status += ' | waiting for path'

        if param_debug:
            vals = ' '.join(f'{int(x):3d}' for x in msg.line.values)
            es = f'{e:+.2f}' if e is not None else '  ---'
            print(f'[{vals}] {mode:6s} e={es} gamma={degrees(gamma):+6.1f} '
                  f'fd={fd:+.3f} | v={v:.3f} w={w:+.2f} {status}')

        # Velocity commands message
        msg_cmd_vel = Twist()
        msg_cmd_vel.linear.x = v
        msg_cmd_vel.angular.z = w
        # Publish velocity commands
        pub_cmd_vel.publish(msg_cmd_vel)



    # Handle tag message
    def handle_tag(msg):
        nonlocal tag, actions, v_stop
        tag = MTAG.get(msg.tag.id, None) # NFC chip number -> tag 1..20
        print(f'New tag: {msg.tag.id} -> {tag}')
        if tag is None or not actions or v_stop:
            return # unknown chip (e.g. an alternative tag) or no path being driven
        if tag == actions[0][1]:
            tag_reached(fd, 'NFC')
        elif tag in passed:
            pass   # a tag we already passed (e.g. the start tag read again when driving off)
        elif tag in [a[1] for a in actions]:
            # A later tag of the path (e.g. a new path arrived while driving, or a chip was not read):
            # the robot is still on the planned path -> skip the actions before it and continue
            while actions[0][1] != tag:
                skipped = actions.pop(0)[1]
                passed.append(skipped)
                print(f'>>> tag {skipped} skipped (tag {tag} is further along the path)')
            tag_reached(fd, 'NFC')
        else:
            print(f'!!! Unexpected tag {tag}, expected {actions[0][1]}: '
                  f'the robot is not on the planned path -> STOP')
            v_stop = True
            actions = []



    # Handle the path (from path_planning): list of tags, published together with the actions
    def handle_path_tags(msg):
        nonlocal path
        path = [t.tag.id for t in msg.tags]
        # The two messages can arrive in either order
        if actions and path and path[-1] == actions[-1][1] and not passed:
            passed.append(path[0])

    # Handle path actions (from path_planning): list of (name, next tag, distance to it).
    # The robot must be standing at the start tag of the path.
    def handle_actions(msg):
        nonlocal actions, seg_start, v_stop
        actions = [(a.action.name, a.action.id, a.action.distance) for a in msg.actions]
        print(f'New path actions: {actions}')
        passed.clear()
        if not actions:
            v_stop = True
            print('>>> Empty path (no path found, or start = goal): standing still')
            return
        if path and path[-1] == actions[-1][1]:
            passed.append(path[0])
        seg_start = fd
        v_stop = False
        next_action()



    rclpy.init()
    node = Node('control_line')

    try:
        # Controller parameters (run with: ros2 run amsagv control_line --ros-args -p kp:=1.5 ...)
        # Pass floats as floats (1.0, not 1).
        param_v = node.declare_parameter('v', 0.10).value             # Forward velocity, m/s (0 = steering-only test; 0.15 is about the max for the tight curves)
        param_kp = node.declare_parameter('kp', 1.5).value            # Proportional gain
        param_kd = node.declare_parameter('kd', 0.0).value            # Derivative gain
        param_w_max = node.declare_parameter('w_max', 2.0).value      # Max angular velocity, rad/s
        param_sign = node.declare_parameter('sign', 1.0).value        # Set to -1.0 if it steers away from the line
        # Cart-angle limit, deg. 80: the track's 7.5 cm curves need ~60 deg plus margin (simulation
        # of that curve with the sensor geometry: 60 -> stops in the curve like the robot, 80 -> passes)
        param_gamma_max = radians(node.declare_parameter('gamma_max', 80.0).value)
        param_gamma_stop = radians(node.declare_parameter('gamma_stop', 100.0).value) # Stop if the cart is folded, deg
        # Line lost (tight curve): turn the cart towards the side where it was seen last (w_search),
        # then creep at search_v on the tightest arc; give up after search_time or search_dist
        param_search_time = node.declare_parameter('search_time', 3.0).value             # s (0 = no search)
        param_w_search = node.declare_parameter('w_search', 1.0).value                   # rad/s
        param_search_v = node.declare_parameter('search_v', 0.03).value                  # m/s
        param_search_dist = node.declare_parameter('search_dist', 0.10).value            # m
        # Slowest speed in sharp curves, m/s
        param_v_floor = node.declare_parameter('v_floor', 0.03).value
        # Hold the cart angle at the limit: rear axle -> swivel joint (as in agv.py), gain 1/s
        param_d = node.declare_parameter('joint_dist', 0.1207).value
        param_kg = node.declare_parameter('kg', 3.0).value
        # Which part of the line to follow: center, left (takes left branches) or right
        param_mode = node.declare_parameter('mode', 'center').value
        # Half of the tape width, in sensor spacings (measured: edges at 2.47 and 5.38 -> 1.45)
        param_half_width = node.declare_parameter('half_width', 1.45).value
        # Max distance driven straight while the whole sensor is bright (crossroads), m
        param_cross_dist = node.declare_parameter('cross_dist', 0.06).value
        param_debug = node.declare_parameter('debug', True).value
        # Path following: stand still until path_planning sends a path (false = follow the line
        # right away in `mode`, as in Task 2)
        param_wait_path = node.declare_parameter('wait_path', True).value
        # If an NFC tag is not detected this far past its planned position, continue by distance, m
        param_tag_miss = node.declare_parameter('tag_miss', 0.10).value
        # Goal tag (real): keep looking for its chip up to this fraction of the last distance past it
        param_goal_miss = node.declare_parameter('goal_miss', 0.25).value

        v_stop = param_wait_path
        set_mode(param_mode)
        if v_stop:
            print('>>> Waiting for a path: select start and goal in the display')

        # Velocity commands publisher.
        pub_cmd_vel = node.create_publisher(Twist, 'cmd_vel', qos_cmd)
        # Line sensor subscriber
        sub_line = node.create_subscription(LineStamped, 'line', handle_line, qos_sensor)
        # Tag subscriber
        sub_tag = node.create_subscription(TagStamped, 'tag', handle_tag, qos_event)
        # Path actions subscriber
        sub_actions = node.create_subscription(ActionsStamped, 'path_actions', handle_actions, qos_actions)
        # Path tags subscriber (to know the start tag of the path)
        sub_path_tags = node.create_subscription(TagsStamped, 'path_tags', handle_path_tags, qos_actions)

        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Stop the robot
        try:
            pub_cmd_vel.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()



if __name__ == '__main__':
    main()
