#!/usr/bin/env python3
"""Shutdown order shared by the nodes that publish /cmd_vel: stop the robot first, close ROS afterwards.

rclpy's default signal handlers close the ROS context at once, and then no stop command can be sent any more.
"""

import signal
from typing import Any, Callable, List, Optional

STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)

# How long the publisher stays open after the stop command. When it was closed at once, 6-11 % of the stop commands
# were lost: a subscriber on a busy CPU may learn that the publisher is gone before it takes in the last message.
# Publisher.wait_for_all_acked() is no substitute: Fast DDS confirmed nothing within 0.5 s.
STOP_DELIVERY_S = 0.3


def run_until_stop_signal(
    make_node: Callable[[], Any], stop_and_close: Callable[[Any], None], args: Optional[List[str]] = None
) -> None:
    """Run a node until a stop signal arrives, then call stop_and_close(node) with the ROS context still open.

    A signal is only recorded: the loop ends after the current callback, and repeated signals cannot interrupt
    the stop sequence. SIGHUP stays ignored if the process was started that way (nohup), because such a run has
    to outlive its terminal.
    """
    import rclpy    # not at module level: recovery_controller must stay importable without ROS 2

    received: List[int] = []
    rclpy.init(args=args, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    for sig in STOP_SIGNALS:
        if sig != signal.SIGHUP or signal.getsignal(sig) != signal.SIG_IGN:
            signal.signal(sig, lambda signum, _frame: received.append(signum))
    node = make_node()
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not received:
            executor.spin_once(timeout_sec=0.1)     # the timeout lets an idle node notice the signal
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        stop_and_close(node)
