#!/usr/bin/env python3
"""Sim2Sim only: once goaway_locomotion_node answers, walk it Damping -> JointLock -> Velocity,
so the mock robot stands on the walk policy, ready for goals (an operator does this on the robot).

Uses goaway_locomotion's API (/api/goaway_locomotion/request|response). A refused step is retried
until retry_limit; then it gives up and logs why. Exits once Velocity is confirmed.
"""

import json
import time

import rclpy
from rclpy.node import Node
from unitree_api.msg import Request, Response

API_GET_STATE = 1001
API_SET_STATE = 1002

STEPS = (('Damping', 1.5), ('JointLock', 3.5), ('Velocity', 3.0))


class AutoStand(Node):

    def __init__(self):
        super().__init__('auto_stand')
        self.declare_parameter('start_delay_sec', 3.0)
        self.declare_parameter('retry_limit', 20)
        self._pub = self.create_publisher(Request, '/api/goaway_locomotion/request', 10)
        self.create_subscription(Response, '/api/goaway_locomotion/response', self._on_response, 10)
        self._pending = {}
        self._replies = {}
        self._next_id = int(time.time() * 1000) % 1_000_000_000

    def _send(self, api_id, parameter=''):
        self._next_id += 1
        req = Request()
        req.header.identity.id = self._next_id
        req.header.identity.api_id = api_id
        req.parameter = parameter
        self._pending[self._next_id] = api_id
        self._pub.publish(req)
        return self._next_id

    def _on_response(self, msg):
        rid = msg.header.identity.id
        if rid in self._pending:
            self._pending.pop(rid)
            try:
                self._replies[rid] = json.loads(msg.data or '{}')
            except ValueError:
                self._replies[rid] = {}

    def _call(self, api_id, parameter='', timeout=2.0):
        rid = self._send(api_id, parameter)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if rid in self._replies:
                return self._replies.pop(rid)
        self._pending.pop(rid, None)
        return None

    def _spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def run(self):
        log = self.get_logger()
        while rclpy.ok() and self._call(API_GET_STATE) is None:
            log.info('waiting for goaway_locomotion_node', throttle_duration_sec=10.0)
            self._spin_for(1.0)
        self._spin_for(float(self.get_parameter('start_delay_sec').value))
        limit = int(self.get_parameter('retry_limit').value)
        for state, wait in STEPS:
            for attempt in range(limit):
                reply = self._call(API_SET_STATE, json.dumps({'state': state}), timeout=5.0) or {}
                if reply.get('state') == state:
                    break
                log.warn(f"{state} refused ({reply.get('reason', 'no reply')}), retrying")
                self._spin_for(1.0)
            else:
                log.error(f'gave up on {state}')
                return False
            log.info(f'{state}')
            self._spin_for(wait)
        st = self._call(API_GET_STATE) or {}
        ok = st.get('state') == 'Velocity'
        if ok:
            log.info('standing on the walk policy (Velocity)')
        else:
            log.error(f"not in Velocity after the bring-up: {st.get('state')}")
        return ok


def main():
    rclpy.init()
    node = AutoStand()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
