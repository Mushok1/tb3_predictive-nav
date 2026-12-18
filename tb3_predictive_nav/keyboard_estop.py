#!/usr/bin/env python3
"""Keyboard emergency stop for real TurtleBot3 runs (same behaviour as the Xbox `estop` node).

Run it in its own terminal and keep that terminal focused:
    ros2 run tb3_predictive_nav keyboard_estop

SPACE or s -> E-STOP latched: cancels every Nav2 goal (and keeps cancelling new ones) and
             publishes zero Twist on /cmd_vel at 30 Hz.
r          -> release the latch (robot stays still until a new goal).
q / Ctrl+C -> stop the robot, then quit.
"""

import select
import sys
import termios
import threading
import tty

import rclpy
from rclpy.signals import SignalHandlerOptions

from tb3_predictive_nav.estop import EStop


class KeyboardEStop(EStop):
    def __init__(self) -> None:
        super().__init__()
        self.quit = False
        self.release_hint = 'r'
        self.get_logger().info('KEYBOARD E-stop: SPACE/s = STOP, r = release, q = stop + quit '
                               '(keep this terminal focused)')

    def handle_key(self, key: str) -> None:
        if key in (' ', 's', 'S'):
            self._latch('keyboard')
        elif key in ('r', 'R') and self.latched:
            self.latched = False
            self.get_logger().warn('E-STOP RELEASED (r). Robot stays still until a new goal.')
            self._publish_state()
        elif key in ('q', 'Q', '\x03'):
            self._latch('quit')
            self.quit = True


def main() -> None:
    if not sys.stdin.isatty():
        print('keyboard_estop needs an interactive terminal', file=sys.stderr)
        sys.exit(1)
    # Handle Ctrl+C ourselves: rclpy's default handler invalidated the context first, so the final
    # zero-velocity command could not be published (18 Dec 2026 traceback "context is invalid").
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = KeyboardEStop()
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while rclpy.ok() and not node.quit:
            if select.select([sys.stdin], [], [], 0.1)[0]:
                node.handle_key(sys.stdin.read(1))
    except KeyboardInterrupt:
        node._latch('Ctrl+C')
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        for _ in range(5):          # make sure the zero command gets out before exiting
            node._send_zero()
        rclpy.shutdown()            # stops the spin thread
        spinner.join(timeout=2.0)
        node.destroy_node()


if __name__ == '__main__':
    main()
