#!/usr/bin/env python3
"""Xbox-controller emergency stop for real TurtleBot3 runs.

Press B (button 1)  -> E-STOP latched:
    * cancels every active Nav2 NavigateToPose / NavigateThroughPoses goal
      (and keeps cancelling any new goal while latched),
    * publishes zero Twist on /cmd_vel at 30 Hz so the Burger halts.
Press START (button 7) -> release the latch (robot stays still until a new goal / LB teleop).

Dead-man: once the controller has been seen, if /joy stops arriving for `joy_timeout` s
(controller unplugged, battery dead, joy_node crashed), the E-stop latches automatically.
"""

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool

CANCEL_SERVICES = (
    '/navigate_to_pose/_action/cancel_goal',
    '/navigate_through_poses/_action/cancel_goal',
    '/follow_waypoints/_action/cancel_goal',
)


class EStop(Node):
    def __init__(self) -> None:
        super().__init__('estop')
        self.stop_button = self.declare_parameter('stop_button', 1).value       # B
        self.release_button = self.declare_parameter('release_button', 7).value  # START
        self.joy_timeout = self.declare_parameter('joy_timeout', 0.5).value
        self.cmd_vel_topic = self.declare_parameter('cmd_vel', '/cmd_vel').value
        self.release_hint = 'START'

        self.latched = False
        self.last_joy = None
        self.joy_lost_reported = False
        self.prev_buttons = []

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.state_pub = self.create_publisher(Bool, '/estop', 10)
        self.cancel_clients = [self.create_client(CancelGoal, s) for s in CANCEL_SERVICES]
        self.create_subscription(Joy, '/joy', self._joy_cb, 10)

        self.create_timer(1.0 / 30.0, self._hold_stop)      # zero velocity while latched
        self.create_timer(0.5, self._keep_cancelling)       # kill any goal sent while latched
        self.create_timer(0.1, self._check_joy_alive)
        self.create_timer(1.0, self._publish_state)
        self.get_logger().info(
            f'E-stop ready: B (button {self.stop_button}) = STOP, '
            f'START (button {self.release_button}) = release, joy dead-man {self.joy_timeout:.1f} s')

    # ---------------------------------------------------------------- inputs
    def _pressed(self, buttons, idx) -> bool:
        now = idx < len(buttons) and buttons[idx] == 1
        before = idx < len(self.prev_buttons) and self.prev_buttons[idx] == 1
        return now and not before

    def _joy_cb(self, msg: Joy) -> None:
        self.last_joy = self.get_clock().now()
        if self.joy_lost_reported:
            self.get_logger().info('Controller signal back.')
            self.joy_lost_reported = False
        if self._pressed(msg.buttons, self.stop_button):
            self._latch('B pressed')
        elif self._pressed(msg.buttons, self.release_button) and self.latched:
            self.latched = False
            self.get_logger().warn('E-STOP RELEASED (START). Robot stays still until a new goal or LB teleop.')
            self._publish_state()
        self.prev_buttons = list(msg.buttons)

    def _check_joy_alive(self) -> None:
        if self.last_joy is None:
            return
        age = (self.get_clock().now() - self.last_joy).nanoseconds * 1e-9
        if age > self.joy_timeout and not self.joy_lost_reported:
            self.joy_lost_reported = True
            self._latch(f'controller signal lost for {age:.1f} s')

    # ---------------------------------------------------------------- actions
    def _latch(self, reason: str) -> None:
        if not self.latched:
            self.get_logger().error(f'*** E-STOP LATCHED: {reason}. Press {self.release_hint} to release. ***')
        self.latched = True
        self._cancel_all()
        self._send_zero()
        self._publish_state()

    def _cancel_all(self) -> None:
        req = CancelGoal.Request()  # zero goal_id + zero stamp = cancel ALL goals
        for client in self.cancel_clients:
            if client.service_is_ready():
                client.call_async(req)

    def _send_zero(self) -> None:
        self.cmd_pub.publish(Twist())

    def _hold_stop(self) -> None:
        if self.latched:
            self._send_zero()

    def _keep_cancelling(self) -> None:
        if self.latched:
            self._cancel_all()

    def _publish_state(self) -> None:
        self.state_pub.publish(Bool(data=self.latched))


def main() -> None:
    rclpy.init()
    node = EStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.latched:
            node._send_zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
