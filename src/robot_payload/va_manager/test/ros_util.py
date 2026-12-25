"""Nodes spinning in the background, for tests."""

from contextlib import contextmanager
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor


@contextmanager
def spinning(*make, args=()):
    """Start rclpy, make each node and spin them all: yields the nodes."""
    rclpy.init(args=['--ros-args', *args])
    nodes = [m() for m in make]
    executor = MultiThreadedExecutor(num_threads=8)
    for n in nodes:
        executor.add_node(n)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        yield nodes
    finally:
        executor.shutdown()
        for n in nodes:
            if hasattr(n, 'shutdown'):
                n.shutdown()
            n.destroy_node()
        rclpy.try_shutdown()
        spinner.join(5)


def until(cond, timeout=15.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False
