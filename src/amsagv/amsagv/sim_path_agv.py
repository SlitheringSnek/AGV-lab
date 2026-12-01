#!/usr/bin/python3
# -*- coding: utf-8 -*-
'''Fake AGV for testing path following without the robot.

Replaces `agv` + `tag_reader`: integrates the travelled distance from cmd_vel, publishes a line
message with the line always under the middle of the sensor, and publishes the NFC chip number of
every real tag (1-20) on the planned path when the robot drives over it. Virtual tags (101+) have no
chip, so nothing is published for them (control_line has to use the distance).

It does NOT simulate the geometry: it assumes control_line always takes the planned branch.
It tests the action logic (switching sides, NFC/distance tag detection, stop at the goal, new path).

Run (together with path_planning, control_line and display):
  python3 -m amsagv.sim_path_agv
  python3 -m amsagv.sim_path_agv --ros-args -p miss_tag:=12   # pretend the NFC chip of tag 12 is not read
'''
import rclpy
from rclpy.executors import ExternalShutdownException
from amsagv.ams import Node, qos_cmd, qos_sensor, qos_event, qos_actions
from geometry_msgs.msg import Twist
from amsagv_msgs.msg import LineStamped, TagStamped, TagsStamped
from amsagv.graph_gen import tag_map
from amsagv.world import MTAG

CHIP = {tag: chip for chip, tag in MTAG.items()} # tag 1..20 -> NFC chip number
LINE_VALUES = [40, 40, 180, 185, 180, 40, 40]     # bright tape under sensors 2..4 (middle = 3)
DT = 0.02                                         # 50 Hz, like agv.py



def main():
    fd = 0.0       # Travelled distance
    v = 0.0        # Commanded forward velocity
    route = []     # [(tag, fd at which its NFC chip is under the reader)] still ahead
    goal = None    # Last tag of the current path (where the robot ends up)

    def handle_cmd_vel(msg):
        nonlocal v
        v = msg.linear.x

    def handle_path_tags(msg):
        nonlocal route, goal
        path = [t.tag.id for t in msg.tags]
        if not path:
            return
        if goal is not None and path[0] != goal:
            print(f'[sim] note: new path starts at {path[0]}, robot was at {goal} -> teleporting it')
        route = []
        s = fd + param_start_offset # robot really stands start_offset m before the start tag
        for a, b in zip(path[:-1], path[1:]):
            links = tag_map[a]
            dist = next(links[i + 1] for i in range(0, len(links), 2) if links[i] == b)
            s += dist
            if b in CHIP:
                route.append((b, s))
        goal = path[-1]
        print(f'[sim] new path {path}; NFC tags ahead: ' +
              ', '.join(f'{t} at +{p - fd:.3f} m' for t, p in route))

    def handle_timer():
        nonlocal fd
        fd += v * DT

        msg = LineStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.line.values = LINE_VALUES
        msg.line.left = 4.5
        msg.line.right = 1.5
        msg.line.heading = 0.0
        msg.line.distance = fd
        pub_line.publish(msg)

        while route and fd >= route[0][1]:
            tag, _ = route.pop(0)
            if tag == param_miss_tag:
                print(f'[sim] fd={fd:.3f}: over tag {tag}, but its chip is NOT read (miss_tag)')
                continue
            t = TagStamped()
            t.tag.id = CHIP[tag]
            pub_tag.publish(t)
            print(f'[sim] fd={fd:.3f}: NFC chip of tag {tag} read')



    rclpy.init()
    node = Node('sim_path_agv')

    try:
        param_miss_tag = node.declare_parameter('miss_tag', 0).value # Tag whose chip is never read
        # The robot stands this far (m) BEFORE the selected start tag (simulates a wrong start click)
        param_start_offset = node.declare_parameter('start_offset', 0.0).value

        pub_line = node.create_publisher(LineStamped, 'line', qos_sensor)
        pub_tag = node.create_publisher(TagStamped, 'tag', qos_event)
        sub_cmd_vel = node.create_subscription(Twist, 'cmd_vel', handle_cmd_vel, qos_cmd)
        sub_path_tags = node.create_subscription(TagsStamped, 'path_tags', handle_path_tags, qos_actions)
        timer = node.create_timer(DT, handle_timer)
        print('[sim] fake AGV running (line always centred, NFC chips of real tags on the path)')

        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()



if __name__ == '__main__':
    main()
