#!/usr/bin/env python3
"""Owns maps/c2/: publishes its graph_maps_hash and replaces it on a C2 sync.

    /graph_maps_hash            std_msgs/String, latched; '' when maps/c2/ is empty
    /map_manager/sync_c2_maps   htxgrrt_msgs/srv/MapSyncTrigger

The sync downloads into c2.tmp/, checks the hash, then swaps the folder, so a failure keeps
the old maps. Refused while a navplan runs: a map switch must not find the folder mid-swap.
The robot agent calls it during the C2 handshake (phase 2).

Map lookup (map_id -> file) is the map_store library, imported by the nodes that need it.
"""

import threading

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from htxgrrt_msgs.msg import NavigationPlan, RobotMainStatus
from htxgrrt_msgs.srv import MapSyncTrigger
from map_manager.map_store import MapStore
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)

BUSY_STATES = frozenset({RobotMainStatus.NAVIGATING, RobotMainStatus.MAP_SWITCHING})


class MapManagerNode(Node):

    def __init__(self):
        super().__init__('map_manager')
        self.declare_parameter('maps_dir', '~/.htxgrrt/maps')
        self.declare_parameter('status_topic', '/robot_main_status')
        self.declare_parameter('download_timeout_sec', 10.0)
        # Re-hash now and then, so a hand-edited folder still shows in the status.
        self.declare_parameter('rehash_period_sec', 15.0)

        self._store = MapStore(self.get_parameter('maps_dir').value)
        self._lock = threading.Lock()
        self._status = None
        self._hash = None

        self._hash_pub = self.create_publisher(String, '/graph_maps_hash', LATCHED)
        aux = ReentrantCallbackGroup()
        self.create_subscription(RobotMainStatus, self.get_parameter('status_topic').value,
                                 self._status_cb, 10, callback_group=aux)
        self.create_service(MapSyncTrigger, '~/sync_c2_maps', self._sync_cb,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(float(self.get_parameter('rehash_period_sec').value),
                          self._publish_hash, callback_group=aux)

        self._store.recover_c2()
        self._publish_hash()
        self.get_logger().info(f'map_manager ready; maps_dir={self._store.root}')

    def _status_cb(self, msg):
        with self._lock:
            self._status = msg

    def _publish_hash(self, value=None):
        value = self._store.graph_maps_hash() if value is None else value
        with self._lock:
            changed = value != self._hash
            self._hash = value
        if changed:
            self._hash_pub.publish(String(data=value))
            self.get_logger().info(f'graph_maps_hash -> {value[:12] or "(none)"}')

    def _busy_reason(self):
        with self._lock:
            st = self._status
        if st is None:
            return None
        if st.navigation_state in BUSY_STATES:
            return f"robot is '{st.navigation_state}'"
        if st.current_navplan_status in (NavigationPlan.ACCEPTED, NavigationPlan.EXECUTING):
            return f'navplan {st.current_navplan_id} is {st.current_navplan_status}'
        return None

    def _sync_cb(self, request, response):
        reason = self._busy_reason()
        if reason is not None:
            response.success = False
            response.message = f'C2 map sync refused: {reason}'
            response.graph_maps_hash = self._store.graph_maps_hash()
        else:
            ok, message, value = self._store.sync_c2(
                request.base_url, list(request.map_ids), request.expected_hash,
                timeout=float(self.get_parameter('download_timeout_sec').value))
            response.success, response.message, response.graph_maps_hash = ok, message, value
            self._publish_hash(value)
        # Two call sites on purpose: rclpy raises if one call site changes severity.
        if response.success:
            self.get_logger().info(response.message)
        else:
            self.get_logger().error(response.message)
        return response


def main():
    rclpy.init()
    node = MapManagerNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
