#!/usr/bin/env python3
"""Instant Keyboard Emergency Stop (E-Stop) for Real TurtleBot3 Burger.

Controls (no Enter needed):
  SPACE / s / x  -> INSTANT E-STOP (latches /estop=True & streams /cmd_vel=0 at 20 Hz)
  r              -> RESUME (releases /estop=False)
  q / Ctrl+C     -> Sends final stop and exits
"""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool


class KeyboardEStopNode(Node):
    def __init__(self) -> None:
        super().__init__('keyboard_estop')
        self.estop_pub = self.create_publisher(Bool, '/estop', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.stopped = False
        self.timer = self.create_timer(0.05, self._tick)  # 20 Hz heartbeat

    def _tick(self) -> None:
        msg = Bool()
        msg.data = self.stopped
        self.estop_pub.publish(msg)
        if self.stopped:
            self.cmd_pub.publish(Twist())

    def trigger_stop(self) -> None:
        self.stopped = True
        msg = Bool()
        msg.data = True
        self.estop_pub.publish(msg)
        self.cmd_pub.publish(Twist())
        print('\r\033[1;31m[E-STOP ACTIVE] ROBOT STOPPED — press [r] to resume, [q] to quit\033[0m   ', end='', flush=True)

    def release_stop(self) -> None:
        self.stopped = False
        msg = Bool()
        msg.data = False
        self.estop_pub.publish(msg)
        print('\r\033[1;32m[ARMED / RUNNING] Press [SPACE] ANYTIME for instant E-STOP        \033[0m', end='', flush=True)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = KeyboardEStopNode()

    if not sys.stdin.isatty():
        node.get_logger().error('keyboard_estop requires an interactive terminal (TTY).')
        node.destroy_node()
        rclpy.shutdown()
        return

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    print('\n============================================================')
    print('  TURTLEBOT3 KEYBOARD EMERGENCY STOP (E-STOP)')
    print('  [SPACE] or [s] : INSTANT STOP (latches motors at 0.0)')
    print('  [r]            : Resume autonomous motion')
    print('  [q] / Ctrl+C   : Stop robot and exit')
    print('============================================================')
    node.release_stop()

    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            rlist, _, _ = select.select([sys.stdin], [], [], 0.02)
            if rlist:
                ch = sys.stdin.read(1)
                if ch in (' ', 's', 'S', 'x', 'X', '\n', '\r'):
                    node.trigger_stop()
                elif ch in ('r', 'R'):
                    node.release_stop()
                elif ch in ('q', 'Q', '\x03'):
                    node.trigger_stop()
                    print('\nExiting keyboard_estop (robot stopped).')
                    break
    except KeyboardInterrupt:
        node.trigger_stop()
        print('\nInterrupted — robot stopped.')
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        if rclpy.ok():
            try:
                node.trigger_stop()
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
