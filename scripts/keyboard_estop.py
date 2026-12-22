#!/usr/bin/env python3
"""Keyboard Emergency Stop for the real TurtleBot3 Burger.

Keys (no Enter needed):
  SPACE / e / s / ENTER  -> LATCH E-STOP immediately:
                            * publishes True on /estop (halts predictive_safety_filter)
                            * cancels all active Nav2 goals & recovery behaviors
                            * streams zero Twist on /cmd_vel & /cmd_vel_raw at 40 Hz
  r                      -> RELEASE E-STOP (robot stays still until next goal)
  q / Ctrl+C             -> send zero velocity and exit cleanly
"""

import select
import sys
import termios
import threading
import tty

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool

CANCEL_SERVICES = (
    '/navigate_to_pose/_action/cancel_goal',
    '/navigate_through_poses/_action/cancel_goal',
    '/follow_waypoints/_action/cancel_goal',
    '/follow_path/_action/cancel_goal',
    '/spin/_action/cancel_goal',
    '/backup/_action/cancel_goal',
)

STOP_KEYS = {' ', 'e', 'E', 's', 'S', '\r', '\n', '\x1b'}  # SPACE, e, s, Enter, Esc


class KeyboardEStop(Node):
    def __init__(self) -> None:
        super().__init__('keyboard_estop')
        self._lock = threading.Lock()
        self.latched = False

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.raw_pub = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.state_pub = self.create_publisher(Bool, '/estop', 10)
        self.cancel_clients = [self.create_client(CancelGoal, s) for s in CANCEL_SERVICES]

        self.create_timer(1.0 / 40.0, self._hold_stop)      # 40 Hz zero velocity while latched
        self.create_timer(0.3, self._keep_cancelling)       # cancel any goal while latched
        self.create_timer(0.2, self._publish_state)         # 5 Hz /estop heartbeat

    def trigger_estop(self, key_label: str) -> None:
        with self._lock:
            newly_latched = not self.latched
            self.latched = True
        self._publish_state()
        self._send_zero()
        self._cancel_all()
        if newly_latched:
            sys.stdout.write(
                '\r\n\033[1;41;97m *** E-STOP LATCHED (%s) — ROBOT STOPPED *** \033[0m\a\r\n'
                '  Holding zero velocity & cancelling all Nav2 goals. Press [r] to release.\r\n'
                % key_label
            )
            sys.stdout.flush()

    def release_estop(self) -> None:
        with self._lock:
            was_latched = self.latched
            self.latched = False
        self._publish_state()
        if was_latched:
            sys.stdout.write(
                '\r\n\033[1;32m [OK] E-STOP RELEASED — robot remains still until next goal. \033[0m\r\n'
                '  Armed: press SPACE (or e / s / Enter / Esc) anytime to STOP.\r\n'
            )
            sys.stdout.flush()

    def _cancel_all(self) -> None:
        req = CancelGoal.Request()  # zero goal_id + zero stamp = cancel ALL goals
        for client in self.cancel_clients:
            if client.service_is_ready():
                client.call_async(req)

    def _send_zero(self) -> None:
        z = Twist()
        self.cmd_pub.publish(z)
        self.raw_pub.publish(z)

    def _hold_stop(self) -> None:
        with self._lock:
            is_latched = self.latched
        if is_latched:
            self._send_zero()

    def _keep_cancelling(self) -> None:
        with self._lock:
            is_latched = self.latched
        if is_latched:
            self._cancel_all()

    def _publish_state(self) -> None:
        with self._lock:
            is_latched = self.latched
        self.state_pub.publish(Bool(data=is_latched))


def main() -> None:
    if not sys.stdin.isatty():
        print('ERROR: keyboard_estop.py must be run in an interactive terminal.', file=sys.stderr)
        sys.exit(1)

    rclpy.init()
    node = KeyboardEStop()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        sys.stdout.write(
            '\033[1;33m========================================================\033[0m\r\n'
            '\033[1;33m  TurtleBot3 KEYBOARD E-STOP (Keep this window focused) \033[0m\r\n'
            '\033[1;33m========================================================\033[0m\r\n'
            '  [SPACE] / [e] / [s] / [Enter] / [Esc]  ->  EMERGENCY STOP\r\n'
            '  [r]                                    ->  Release E-STOP\r\n'
            '  [q] / [Ctrl+C]                         ->  Stop & quit\r\n'
            '--------------------------------------------------------\r\n'
            '  Status: \033[1;32mARMED\033[0m (waiting for keypress...)\r\n'
        )
        sys.stdout.flush()

        while rclpy.ok():
            ready, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not ready:
                continue
            ch = sys.stdin.read(1)
            if ch in ('q', 'Q', '\x03'):  # q or Ctrl+C
                node._send_zero()
                sys.stdout.write('\r\nExiting keyboard E-stop (sent zero velocity).\r\n')
                sys.stdout.flush()
                break
            elif ch in STOP_KEYS:
                label = 'SPACE' if ch == ' ' else ('ENTER' if ch in ('\r', '\n') else ('ESC' if ch == '\x1b' else ch))
                node.trigger_estop(label)
            elif ch in ('r', 'R'):
                node.release_estop()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        try:
            node._send_zero()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
