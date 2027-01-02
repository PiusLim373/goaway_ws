#!/usr/bin/env python3
"""Sim2Sim stand-in for the Go2's Unitree services (the simulator has none).

    mode htx:     motion_switcher CheckMode answers "released" (no Unitree controller), so
                  goaway_quadruped_controller reports HTX and allows unpause while walking.
    mode unitree: CheckMode answers "mcf", sport calls get a reply, and /lf/sportmodestate follows
                  them (stand up, lie down, ...). Only the reported state: nothing moves the body.
                  Move requests are counted, not executed.
    The mode parameter is the one at the start; SelectMode and ReleaseMode change it (use_unitree
    and use_htx).

Never run this on the robot: it would answer for the real motion switcher.
"""

import json

import rclpy
from rclpy.node import Node
from unitree_api.msg import Request, Response
from unitree_go.msg import SportModeState

API_CHECK_MODE = 1001
API_SELECT_MODE = 1002
API_RELEASE_MODE = 1003
API_SPORT_MOVE = 1008
# Sport call -> the error_code the real Go2 then reports
DAMPING = 1001
LIE_DOWN = 2006
STATE_AFTER = {1001: DAMPING, 1002: 100, 1004: 1002, 1005: LIE_DOWN}
LIE_DOWN_SEC = 1.0   # then damping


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
        self._code = 100
        self._code_at = self.get_clock().now()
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
            return
        if req.header.identity.api_id == API_SELECT_MODE:
            self._mode = 'unitree'
            self._set_code(DAMPING)   # it takes over lying down
        elif req.header.identity.api_id == API_RELEASE_MODE:
            self._mode = 'htx'
        self.get_logger().info(f'mock motion switcher: {self._mode}')
        self._reply(self._sw_pub, req)

    def _set_code(self, code):
        self._code = code
        self._code_at = self.get_clock().now()

    def _on_sport(self, req):
        if req.header.identity.api_id in STATE_AFTER:
            self._set_code(STATE_AFTER[req.header.identity.api_id])
        if req.header.identity.api_id == API_SPORT_MOVE:
            self._moves += 1
            if self._moves % 100 == 1:
                self.get_logger().info(f'sport Move requests: {self._moves} (not executed)')
        self._reply(self._sport_pub, req)

    def _tick(self):
        if self._mode != 'unitree':
            return
        age = (self.get_clock().now() - self._code_at).nanoseconds * 1e-9
        if self._code == LIE_DOWN and age > LIE_DOWN_SEC:
            self._set_code(DAMPING)
        s = SportModeState()
        s.error_code = self._code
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
