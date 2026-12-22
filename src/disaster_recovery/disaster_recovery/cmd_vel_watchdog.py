#!/usr/bin/env python3
"""Stop the robot when the node that drives it was killed or hangs.

turtlebot3_node writes every /cmd_vel to the motor board once, and its separate 0.1 s heartbeat keeps the board
satisfied. If the sender is killed (SIGKILL, crash, out of memory), the wheels therefore keep their last speed: on the
robot 0.049 m/s for the whole 5 s watched (#105). This node lives in a process of its own and sends the stop command
that is missing then. It covers the docking node as well, which falls silent when the camera does.
"""

import time
from typing import Any, List, Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from disaster_recovery.stop_signals import STOP_DELIVERY_S, run_until_stop_signal

# Longer than the controller's own dead-man (TELEOP_DEADMAN_TIMEOUT_S = 1.0 s plus one control period): as long as the
# controller lives, it is the one that decides. On the way it sends a command every 0.1 s.
DEFAULT_TIMEOUT_S = 1.2
CHECK_PERIOD_S = 0.1


class CommandWatch:
    """Tells when the base has to be stopped: its last command was a motion, and nothing has followed for too long."""

    def __init__(self, timeout_s: float, now_s: float) -> None:
        if not timeout_s > 0.0:
            raise ValueError(f"timeout must be positive, got {timeout_s}")
        self.timeout_s = timeout_s
        self.last_s = now_s
        self.moving = True      # what the base was told before this process started is unknown

    def command(self, now_s: float, v: float, w: float) -> None:
        self.last_s = now_s
        self.moving = not (v == 0.0 and w == 0.0)       # NaN is no stop command

    def stop_due(self, now_s: float) -> bool:
        return self.moving and now_s - self.last_s > self.timeout_s


class CmdVelWatchdog(Node):
    def __init__(self, **node_kwargs: Any) -> None:
        super().__init__('cmd_vel_watchdog', **node_kwargs)
        timeout_s = float(self.declare_parameter('timeout_s', DEFAULT_TIMEOUT_S).value)
        self.watch = CommandWatch(timeout_s, time.monotonic())
        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Twist, '/cmd_vel', self.cb_cmd_vel, 10)
        # Steady clock: the Pi has no clock chip, so its wall time may jump when the network comes back.
        self.create_timer(CHECK_PERIOD_S, self.check, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Stops the robot after {timeout_s:.1f} s without a command on /cmd_vel.")

    def cb_cmd_vel(self, msg: Twist) -> None:
        """Own stop commands arrive here too: only then the stop counts as sent, until then it is repeated."""
        self.watch.command(time.monotonic(), msg.linear.x, msg.angular.z)

    def check(self) -> None:
        if self.watch.stop_due(time.monotonic()):
            self.stop_robot()
            self.get_logger().warn(
                f"No /cmd_vel for more than {self.watch.timeout_s:.1f} s, and the last one was a motion: stopping.",
                throttle_duration_sec=1.0)

    def stop_robot(self) -> None:
        self.pub_cmd_vel.publish(Twist())


def _stop_and_close(node: CmdVelWatchdog) -> None:
    node.stop_robot()
    time.sleep(STOP_DELIVERY_S)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def main(args: Optional[List[str]] = None) -> None:
    run_until_stop_signal(CmdVelWatchdog, _stop_and_close, args)


if __name__ == '__main__':
    main()
