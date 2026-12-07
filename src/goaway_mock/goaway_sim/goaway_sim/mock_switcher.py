#!/usr/bin/env python3
"""Sim2Sim stand-in for the Go2's Unitree services (the simulator has none).

    mode htx:     motion_switcher CheckMode answers "released" (no Unitree controller), so
                  goaway_quadruped_controller reports HTX and allows unpause while walking.
    mode unitree: CheckMode answers "mcf", sport calls get a reply, /lf/sportmodestate says
                  error_code 100 (balance stand). Move requests are counted, not executed.

Never run this on the robot: it would answer for the real motion switcher.
"""

import json

import rclpy
from rclpy.node import Node
from unitree_api.msg import Request, Response
from unitree_go.msg import SportModeState

API_CHECK_MODE = 1001
API_SPORT_MOVE = 1008


class MockSwitcher(Node):

    def __init__(self):
        super().__init__('mock_switcher')
        self.declare_parameter('mode', 'htx')
        self._mode = str(self.get_parameter('mode').value)
        if self._mode not in ('htx', 'unitree'):
            raise ValueError(f"mode must be htx or unitree, not '{self._mode}'")
        self._sw_pub = self.create_publisher(Response, '/api/motion_switcher/response', 10)
        self._sport_pub = self.create_publisher(Response, '/api/sport/response', 10)
        self._state_pub = self.create_publisher(SportModeState, '/lf/sportmodestate', 10)
        self.create_subscription(Request, '/api/motion_switcher/request', self._on_switcher, 10)
        self.create_subscription(Request, '/api/sport/request', self._on_sport, 10)
        self._moves = 0
        if self._mode == 'unitree':
            self.create_timer(0.05, self._tick)
        self.get_logger().info(f'mock motion switcher: {self._mode}')

    def _reply(self, pub, req, data=''):
        r = Response()
        r.header.identity.id = req.header.identity.id
        r.header.identity.api_id = req.header.identity.api_id
        r.header.status.code = 0
        r.data = data
        pub.publish(r)

    def _on_switcher(self, req):
        if req.header.identity.api_id == API_CHECK_MODE:
            name = '' if self._mode == 'htx' else 'mcf'
            self._reply(self._sw_pub, req, json.dumps({'form': '0', 'name': name}))
        else:
            self._reply(self._sw_pub, req)

    def _on_sport(self, req):
        if req.header.identity.api_id == API_SPORT_MOVE:
            self._moves += 1
            if self._moves % 100 == 1:
                self.get_logger().info(f'sport Move requests: {self._moves} (not executed)')
        self._reply(self._sport_pub, req)

    def _tick(self):
        s = SportModeState()
        s.error_code = 100
        self._state_pub.publish(s)


def main():
    rclpy.init()
    node = MockSwitcher()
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
