#!/usr/bin/env python3
"""The robot side of the C2 link. For now: the boot handshake only.

    /c2_status   std_msgs/String, latched: connecting | connected | bypassed

Reads C2_IP, C2_PORT, C2_BYPASS and ROBOT_ID from the environment (app/goaway_ws/bootup.env,
loaded by compose). With C2_BYPASS=1 it reports bypassed at once. Otherwise it reports
connecting and pings http://C2_IP:C2_PORT/api/health until it answers 200, then connected.

The ping is a placeholder for the phase 2 handshake (over MQTT): send the map inventory, get the
graph's maps, call /map_manager/sync_c2_maps, then report connected. goaway_yasmin holds in
INITIALIZING until this reads connected or bypassed. Once connected it stays connected: a C2
that drops later does not stop the robot.
"""

import os
import threading
import urllib.request

import rclpy
from htxgrrt_msgs.msg import RobotMainStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)

TRUE_VALUES = ('1', 'true', 'yes', 'on')


def env_flag(name, default='0'):
    return os.environ.get(name, default).strip().lower() in TRUE_VALUES


class RobotAgent(Node):

    def __init__(self):
        super().__init__('robot_agent')
        self.declare_parameter('c2_ip', os.environ.get('C2_IP', '127.0.0.1'))
        self.declare_parameter('c2_port', int(os.environ.get('C2_PORT', '3010') or 3010))
        self.declare_parameter('c2_bypass', env_flag('C2_BYPASS'))
        self.declare_parameter('robot_id', os.environ.get('ROBOT_ID', ''))
        self.declare_parameter('retry_sec', 2.0)
        self.declare_parameter('timeout_sec', 2.0)

        self._ip = str(self.get_parameter('c2_ip').value)
        self._port = int(self.get_parameter('c2_port').value)
        self._robot_id = str(self.get_parameter('robot_id').value)
        self._status_pub = self.create_publisher(String, '/c2_status', LATCHED)
        self._status = ''
        self._attempts = 0
        self._lock = threading.Lock()

        if self.get_parameter('c2_bypass').value:
            self._set(RobotMainStatus.C2_BYPASSED)
            self.get_logger().warn('C2_BYPASS set: no C2 handshake')
            return

        self._set(RobotMainStatus.C2_CONNECTING)
        self.get_logger().info(
            f'robot {self._robot_id or "(no ROBOT_ID)"}: C2 handshake with {self._url()}')
        self._timer = self.create_timer(float(self.get_parameter('retry_sec').value),
                                        self._try_handshake)

    def _url(self):
        return f'http://{self._ip}:{self._port}/api/health'

    def _set(self, status):
        self._status = status
        self._status_pub.publish(String(data=status))
        self.get_logger().info(f'c2_status -> {status}')

    def _try_handshake(self):
        if not self._lock.acquire(blocking=False):
            return
        try:
            self._attempts += 1
            timeout = float(self.get_parameter('timeout_sec').value)
            try:
                with urllib.request.urlopen(self._url(), timeout=timeout) as resp:  # noqa: S310
                    ok = resp.status == 200
            except OSError as exc:
                ok = False
                if self._attempts == 1 or self._attempts % 15 == 0:
                    self.get_logger().warn(f'C2 not reachable at {self._url()}: {exc}')
            if ok:
                self._timer.cancel()
                self._set(RobotMainStatus.C2_CONNECTED)
        finally:
            self._lock.release()


def main():
    rclpy.init()
    node = RobotAgent()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
