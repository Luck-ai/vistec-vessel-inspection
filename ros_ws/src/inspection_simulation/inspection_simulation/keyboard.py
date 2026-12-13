"""Terminal teleoperation for the tank simulator."""

import os
import select
import sys
import termios
import time
import tty

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node

from .motion import MAX_SPEED


def main():
    if not sys.stdin.isatty():
        raise SystemExit('Run keyboard in an interactive terminal.')
    rclpy.init()
    node = Node('tank_keyboard')
    pub = node.create_publisher(Twist, 'cmd_vel', 10)
    old = termios.tcgetattr(sys.stdin)
    directions = {'w': (1, 0), 's': (-1, 0), 'a': (0, 1), 'd': (0, -1)}
    print('Hold W/S for depth, A/D for left/right. Space stops. Q quits.')
    deadline = 0.0
    try:
        tty.setcbreak(sys.stdin)
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.05)[0]:
                raw = os.read(sys.stdin.fileno(), 1)
                key = raw.decode('ascii', errors='replace').lower()
                if key in ('q', ''):
                    break
                x, y = directions.get(key, (0, 0))
                msg = Twist()
                msg.linear.x, msg.linear.y = x * MAX_SPEED, y * MAX_SPEED
                deadline = time.monotonic() + 0.3
            if time.monotonic() < deadline:
                pub.publish(msg)
            elif deadline:
                pub.publish(Twist())
                deadline = 0.0
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        if rclpy.ok():
            pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
