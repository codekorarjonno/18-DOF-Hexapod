#!/usr/bin/env python3
"""
console.py

Interactive terminal for the hexapod. Type the same commands you used
in the Arduino Serial Monitor; they are published to /hexapod/command
and the bridge forwards them to the ESP32.

The prompt shows link state: "hexapod>" when connected, "hexapod [no
link]>" when the bridge has lost the board. Commands typed while the
link is down are refused locally rather than silently dropped.

`fetch ...` commands go to the object_pick node (/hexapod/fetch) and its
progress lines (/hexapod/fetch_log) are printed here.

    ros2 run hexapod_bringup console
"""

import sys
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

LOCAL_HELP = """
  local commands
    quit / exit      leave this console (robot keeps its last state)
    help             this text

  fetch (camera finds the object, walks to it and stops in reach)
    fetch            turn to face it, walk to it, stop in reach (then: lower, g, raise)
    fetch calib      object placed where the gripper can grab it: remember that spot
    fetch step       only one move (to watch what it decides)
    fetch see        where the object is right now
    fetch stop / x   stop (robot stands); r opens the gripper

  navigation (Nav2 shows the plan first, nothing moves until you approve)
    go               start the planned path
    cancel           drop the plan, or stop a running navigation

  forwarded to the ESP32 (type ? for the board's own help)
    w s a d          forward / backward / turn left / turn right
    x                stop and settle
    g  r  grip       grab / release / toggle gripper
    1 / 1 d          single gait cycle
    h c p t          stance / center / print pose / leg test
    swing 20         and turn, lift, tuck, stance, speed
    40 5 120         raw board channel write
    twin on / off    joint reports for the RViz twin
    navgait wave     gait Nav2 uses: wave (default) or tripod
    navtsteps 3      tripod in Nav2: rest stand every 3 cycles (0 = off)
    fdrift 2         straight-line fix forward (bdrift = backward)
"""


class Console(Node):

    def __init__(self):
        super().__init__('console')
        self.linked = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, 'hexapod/command', 10)
        self.approve_pub = self.create_publisher(String, 'hexapod/approve', 10)
        self.fetch_pub = self.create_publisher(String, 'hexapod/fetch', 10)
        self.create_subscription(String, 'hexapod/feedback', self.on_feedback, 10)
        self.create_subscription(String, 'hexapod/fetch_log', self.on_feedback, 10)
        self.create_subscription(Bool, 'hexapod/link', self.on_link, latched)

    def prompt(self):
        return 'hexapod> ' if self.linked else 'hexapod [no link]> '

    def redraw(self, text: str):
        sys.stdout.write('\r\033[K' + text + '\n' + self.prompt())
        sys.stdout.flush()

    def on_feedback(self, msg: String):
        self.redraw(msg.data)

    def on_link(self, msg: Bool):
        if msg.data == self.linked:
            return
        self.linked = msg.data
        self.redraw('*** link up ***' if msg.data else '*** link down ***')

    def send(self, text: str):
        self.pub.publish(String(data=text))

    def approve(self, word: str):
        self.approve_pub.publish(String(data=word))

    def fetch(self, word: str):
        self.fetch_pub.publish(String(data=word))


def main():
    rclpy.init()
    node = Console()

    spin_thread = threading.Thread(
        target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print('hexapod console - type help for local commands, ? for board help')
    print('Ctrl-D or "quit" to exit')

    try:
        while rclpy.ok():
            try:
                line = input(node.prompt()).strip()
            except EOFError:
                print()
                break

            if not line:
                continue

            low = line.lower()
            if low in ('quit', 'exit'):
                break
            if low == 'help':
                print(LOCAL_HELP)
                continue
            if low in ('go', 'cancel'):           # Nav2 plan approval (not for the board)
                node.approve(low)
                continue

            if low == 'fetch' or low.startswith('fetch '):   # object_pick node, not the board
                if node.count_subscribers('hexapod/fetch') == 0:
                    print('  object_pick is not running (start it on the Pi: hexfetch)')
                    continue
                if not node.linked:
                    print('  link is down, fetch not started')
                    continue
                node.fetch(low[6:].strip() or 'fetch')
                continue

            if not node.linked:
                print('  link is down, command not sent')
                continue

            if low in ('x', 'stop'):
                node.fetch('stop')                # also stops a running fetch
            node.send(line)
    except KeyboardInterrupt:
        print()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
