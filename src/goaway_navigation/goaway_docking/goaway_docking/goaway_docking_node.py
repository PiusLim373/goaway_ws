"""
Fixed docking: move the robot by a short, exact offset, one request at a time.

/docking (DockingTrigger) is refused unless the robot is unpaused, walking and free of routes and
missions; an accepted one gets an id. /docking_status says how that docking is going, and
goaway_quadruped_controller copies id and status into robot_main_status. /cancel_docking goes back
to idle and keeps the id. Refusals are only answered on the service, so they never overwrite the
docking that is running.

With safety the speeds go through nav2 (/cmd_vel_nav -> velocity_smoother -> collision_monitor ->
/cmd_vel) and the way ahead is checked on the local costmap. Without it they go to /cmd_vel,
unchecked.
"""

from dataclasses import fields
import math
import time

from geometry_msgs.msg import PoseStamped, Twist
from goaway_docking.docking_core import (check_request, check_robot, check_running, Config,
                                         Costmap, Move, Snapshot, STOP)
from htxgrrt_msgs.msg import DockingStatus, RobotMainStatus
from htxgrrt_msgs.srv import DockingTrigger
from nav2_msgs.msg import Costmap as CostmapMsg
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATUS_PERIOD = 0.2
# Zero speed is repeated this long at the end; after that the node is silent
STOP_SEC = 0.5


class DockingNode(Node):
    """All callbacks run one after the other (single-threaded executor), so nothing is locked."""

    def __init__(self):
        super().__init__('goaway_docking')
        default = Config()
        self.cfg = Config(**{f.name: self.declare_parameter(f.name, getattr(default, f.name)).value
                             for f in fields(Config)})
        self._status = self._navigation = self._mission = None
        self._pose = self._costmap = None
        self._status_at = self._odom_at = self._costmap_at = None
        self._odom_frame = 'odom'

        self._move = None
        self._speeds = STOP
        self._stop_until = 0.0
        self._state = DockingStatus(status=DockingStatus.IDLE)
        self._sent_at, self._sent_key = 0.0, None

        self._safe_pub = self.create_publisher(Twist, '/cmd_vel_nav', 1)
        self._direct_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self._status_pub = self.create_publisher(DockingStatus, '/docking_status', LATCHED)
        self._goal_pub = self.create_publisher(PoseStamped, '/docking_goal', LATCHED)

        self.create_subscription(RobotMainStatus, '/robot_main_status', self._on_status, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 1)
        self.create_subscription(String, '/yasmin_state', self._on_navigation, LATCHED)
        self.create_subscription(Bool, '/mission_executor/active', self._on_mission, LATCHED)
        self.create_subscription(CostmapMsg, '/local_costmap/costmap_raw', self._on_costmap, 1)
        self.create_service(DockingTrigger, '/docking', self._docking_cb)
        self.create_service(Trigger, '/cancel_docking', self._cancel_cb)
        self.create_timer(1.0 / self.cfg.control_rate, self._tick)
        self._publish_state()
        self.get_logger().info('goaway_docking ready on /docking')

    # -- what the robot says ----------------------------------------------------------------

    def _on_status(self, msg):
        self._status, self._status_at = msg, time.monotonic()

    def _on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._pose, self._odom_at = (p.x, p.y, yaw), time.monotonic()
        self._odom_frame = msg.header.frame_id or 'odom'

    def _on_navigation(self, msg):
        self._navigation = msg.data

    def _on_mission(self, msg):
        self._mission = msg.data

    def _on_costmap(self, msg):
        m = msg.metadata
        self._costmap = Costmap(msg.data, m.size_x, m.size_y, m.resolution, m.origin.position.x,
                                m.origin.position.y, self.cfg.body)
        self._costmap_at = time.monotonic()

    def _snapshot(self, safety):
        now, st = time.monotonic(), self._status
        status_age, odom_age, costmap_age = (
            None if at is None else now - at
            for at in (self._status_at, self._odom_at, self._costmap_at))
        return Snapshot(
            status_age=status_age, odom_age=odom_age, costmap_age=costmap_age,
            paused=st is None or st.is_paused, walking=st is not None and st.walking_enabled,
            nav_state=self._navigation,
            navplan_status='' if st is None else st.current_navplan_status,
            mission_active=self._mission, safety=safety)

    # -- services ---------------------------------------------------------------------------

    def _docking_cb(self, req, res):
        # float32 on the wire: 0.1 arrives as 0.10000000149
        x, y, yaw = (round(v, 4) if math.isfinite(v) else v
                     for v in (req.offset_x, req.offset_y, req.offset_yaw))
        reason = check_request(req.docking_type, x, y, yaw, req.speed, self.cfg)
        if reason is None and self._move is not None:
            reason = f'docking {self._state.docking_id} is still running'
        if reason is None:
            reason = check_robot(self._snapshot(req.safety), self.cfg)
        if reason is not None:
            res.success, res.message = False, reason
            self.get_logger().warn(f'docking refused: {reason}')
            return res

        speed = req.speed or DockingStatus.MID
        self._move = Move((x, y, yaw), speed, self.cfg, self._pose, time.monotonic())
        self._speeds = STOP
        self._state = DockingStatus(
            docking_id=max(time.time_ns() // 1_000_000, self._state.docking_id + 1),
            docking_type=req.docking_type or DockingStatus.FIXED, offset_x=x, offset_y=y,
            offset_yaw=yaw, speed=speed, safety=req.safety, status=DockingStatus.EXECUTING)
        self._publish_goal()
        self._publish_state()
        res.success, res.docking_id = True, self._state.docking_id
        res.message = f'docking {res.docking_id} started'
        self.get_logger().info(
            f'docking {res.docking_id}: x {x:g} m, y {y:g} m, yaw {yaw:g} deg, {speed}, '
            f'safety {"on" if req.safety else "OFF"}')
        return res

    def _cancel_cb(self, _req, res):
        res.success = self._move is not None
        if res.success:
            self._finish(DockingStatus.IDLE, 'cancelled')
            res.message = f'docking {self._state.docking_id} cancelled'
        else:
            res.message = 'no docking to cancel'
        return res

    # -- moving -----------------------------------------------------------------------------

    def _tick(self):
        now, move = time.monotonic(), self._move
        if move is None:
            if now < self._stop_until:
                self._send(STOP)
            return
        seen = self._snapshot(self._state.safety)
        reason = check_running(seen, self.cfg)
        if reason:
            self._finish(DockingStatus.FAILED, reason)
            return
        speeds = move.update(self._pose, now, self._blocked(seen))
        if move.outcome:
            self._finish(DockingStatus.COMPLETED if move.outcome == 'completed'
                         else DockingStatus.FAILED, move.message)
            return
        self._send(speeds if self._state.safety else self._ramp(speeds))
        self._state.message = move.message
        self._publish_state(STATUS_PERIOD)

    def _blocked(self, seen):
        """Why the way ahead isn't free, or ''."""
        if not self._state.safety:
            return ''
        if seen.costmap_age is None or seen.costmap_age > self.cfg.costmap_timeout:
            return 'no fresh local costmap'
        if self._costmap.blocked(self._move.path_ahead(self._pose), self._pose):
            return 'obstacle ahead'
        return ''

    def _ramp(self, speeds):
        """Speed up gently: without safety no velocity_smoother does it. Stops at once."""
        out = []
        for old, new, accel in zip(self._speeds, speeds, self.cfg.accel):
            step = accel / self.cfg.control_rate
            slower = old * new >= 0.0 and abs(new) <= abs(old)
            out.append(new if slower else max(old - step, min(old + step, new)))
        return tuple(out)

    def _send(self, speeds):
        self._speeds = speeds
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = (float(v) for v in speeds)
        (self._safe_pub if self._state.safety else self._direct_pub).publish(msg)

    def _finish(self, status, message):
        self._send(STOP)
        # A route that took over gets the topic for itself
        routed = self._navigation not in self.cfg.accept_states
        self._stop_until = 0.0 if routed else time.monotonic() + STOP_SEC
        self._state.status, self._state.message = status, message
        self._publish_state()
        self._move = None
        log = self.get_logger()
        text = (f'docking {self._state.docking_id} {status} {message} '
                f'({self._state.remaining_distance * 100:.1f} cm, '
                f'{self._state.remaining_yaw:.1f} deg left)')
        if status == DockingStatus.FAILED:
            log.warn(text)
        else:
            log.info(text)

    def stop(self):
        """Stop the robot when the node goes down in the middle of a docking."""
        if self._move is not None:
            self._finish(DockingStatus.FAILED, 'goaway_docking was stopped')

    # -- out --------------------------------------------------------------------------------

    def _publish_goal(self):
        x, y, yaw = self._move.goal
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), self._odom_frame
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self._goal_pub.publish(msg)

    def _publish_state(self, period=0.0):
        """Publish when status or message changed, or period has passed since the last one."""
        key, now = (self._state.status, self._state.message), time.monotonic()
        if key == self._sent_key and now - self._sent_at < period:
            return
        if self._move is not None:
            self._state.remaining_distance = self._move.remaining_distance
            self._state.remaining_yaw = self._move.remaining_yaw
        self._status_pub.publish(self._state)
        self._sent_key, self._sent_at = key, now


def main():
    rclpy.init()
    node = DockingNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
