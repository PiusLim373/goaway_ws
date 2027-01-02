#!/usr/bin/env python3
"""Gatekeeper between an operator's navigation plan and the state machine that drives it.

The UI never calls goaway_yasmin directly. A plan arrives here on /navigation_plan, is checked
against what the robot is actually doing, turned into a route, and only then forwarded to
yasmin's /execute_route. Same shape as localization_manager, which gates /map_load and
/lichtblick_initialpose in front of nav2.

ROUTES. A plan is a flat waypoint list that may cross maps. A map_switch waypoint (msw) whose
new_map_id differs from its map_id is where the robot relocalizes into the next map, so
the route is cut there: that segment ends on the msw with end_action map_switching, and the
next starts with the msw's copy in the new map (new_map_id, new_map_pose). Maps are named by
map_id (uuid); messages show 'name (id8)'. An msw naming
its own map is a plain pass-through. The last segment ends with the plan's end_action
(idle, wait, station or charge), which yasmin turns into the state it lands in.

WHY A SEPARATE NODE. The checks are about the plan rather than about navigation: does it
start on the map the robot is localized on, does every map change go through an msw, is the
robot free to accept work at all. Keeping them here leaves yasmin owning only goal
dispatch, and gives later per-plan behaviour (end actions, a plan store) somewhere to live
that is not the FSM.

WHY THE CHECK IS DUPLICATED IN YASMIN. This reads robot_main_status, which is a 200 ms
mirror of /yasmin_state, so it can be one tick stale. yasmin re-checks its own state
authoritatively; this one exists to give the operator a good reason string, and to catch the
one case yasmin cannot see -- `paused` is overlaid by quadruped_controller and never appears
on /yasmin_state, so a plan sent while someone is hand-driving the robot would otherwise slip
straight through.

THIS NODE NEVER PUBLISHES /curr_navplan. robot_main_status mirrors that topic's last
message, so publishing a refused plan would overwrite the status of the plan that is actually
running. A refusal is answered on the service alone; yasmin is the topic's only writer, from
admission (`accepted`) onward.
"""

import copy
import json
import threading

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from htxgrrt_msgs.msg import (DockingStatus, NavigationPlan, RobotMainStatus, Route, RouteSegment,
                              Waypoint)
from htxgrrt_msgs.srv import NavigationPlanTrigger, RouteTrigger
from map_manager.map_store import is_map_id, MapStore

# States in which the robot is free to take on a new plan. Everything else is either busy
# (navigating), not ready (unlocalized), handed to the operator (paused), broken (error), or
# doing a task (station, until /station_release).
# The operator is expected to cancel and wait for `canceled` before sending the next plan.
ACCEPTING_STATES = frozenset({
    RobotMainStatus.IDLE,
    RobotMainStatus.CANCELED,
    RobotMainStatus.NAVIGATION_FAILED,
    RobotMainStatus.WAITING,
    RobotMainStatus.CHARGING,
})

END_ACTIONS = (NavigationPlan.IDLE, NavigationPlan.WAIT, NavigationPlan.STATION,
               NavigationPlan.CHARGE)


def state_refusal(navigation_state):
    """Why a plan may not start from navigation_state, or None."""
    if navigation_state in ACCEPTING_STATES:
        return None
    if navigation_state == RobotMainStatus.STATION:
        return 'robot is at a station; release it (/station_release) first'
    return (f"robot is '{navigation_state}'; cancel the current goal and wait for "
            f"'{RobotMainStatus.CANCELED}' first")


def docking_refusal(docking):
    """Why a plan may not start during this DockingStatus (None: no docking so far), or None."""
    if docking is None or docking.status != DockingStatus.EXECUTING:
        return None
    return (f'docking {docking.docking_id} is running; wait for it or cancel it '
            '(/cancel_docking) first')


def check_end_action(end_action, waypoints):
    """Why end_action is not valid for these waypoints, or None."""
    if not end_action:
        return f"plan has no end_action (one of {', '.join(END_ACTIONS)})"
    if end_action not in END_ACTIONS:
        return f"unknown end_action '{end_action}' (one of {', '.join(END_ACTIONS)})"
    if end_action == NavigationPlan.CHARGE and waypoints[-1].type != Waypoint.CHARGER:
        return 'end_action charge needs the last waypoint to be a charger'
    return None


def pose_unset(pose):
    """True for a pose the sender left out.

    Omitted fields arrive as defaults and a ROS 2 quaternion defaults to identity, so an
    omitted pose reads as the origin facing +x; that exact pose counts as unset. An all-zero
    quaternion is no orientation at all.
    """
    p, q = pose.position, pose.orientation
    if q.x == 0.0 and q.y == 0.0 and q.z == 0.0 and q.w == 0.0:
        return True
    return (p.x == 0.0 and p.y == 0.0 and p.z == 0.0
            and q.x == 0.0 and q.y == 0.0 and q.z == 0.0 and q.w == 1.0)


def switches_map(wp):
    """An msw that changes map. One naming its own map is a plain pass-through."""
    return wp.type == Waypoint.MAP_SWITCH and wp.new_map_id != wp.map_id


def _quoted(map_id):
    return f"'{map_id}'"


def _check_map(map_id, map_exists, label):
    if not is_map_id(map_id):
        return f"'{map_id}' is not a map_id"
    if not map_exists(map_id):
        return f'map {label(map_id)} does not exist'
    return None


def check_waypoints(waypoints, current_map, map_exists, label=_quoted):
    """Returns None if the waypoints make a valid route from current_map, else the reason.

    Walks the list tracking the map the robot will be on. Only a switching msw changes it,
    so every waypoint must name that map. label(map_id) renders a map for the message.
    """
    cur = current_map
    for i, wp in enumerate(waypoints):
        where = f'waypoint {i} (id {wp.id})'
        reason = _check_map(wp.map_id, map_exists, label)
        if reason is not None:
            return f'{where}: {reason}'
        if i == 0 and wp.map_id != cur:
            return (f'plan starts on map {label(wp.map_id)} but the robot is localized on '
                    f'{label(cur)}')
        if wp.map_id != cur:
            return (f'{where} is on map {label(wp.map_id)} but the robot will be on '
                    f'{label(cur)}; a map change needs a map_switch waypoint before it')
        if wp.type != Waypoint.MAP_SWITCH:
            continue

        if not wp.new_map_id:
            return f'{where}: map_switch waypoint has no new_map_id'
        reason = _check_map(wp.new_map_id, map_exists, label)
        if reason is not None:
            return f'{where}: new_map_id {reason}'
        if pose_unset(wp.new_map_pose):
            return f'{where}: map_switch waypoint has no new_map_pose'
        if i + 1 < len(waypoints) and waypoints[i + 1].map_id != wp.new_map_id:
            return (f'{where} switches to {label(wp.new_map_id)} but the next waypoint is on '
                    f'{label(waypoints[i + 1].map_id)}')
        cur = wp.new_map_id
    return None


def build_route(waypoints, end_action=NavigationPlan.IDLE):
    """One segment per map, cut at each switching msw; the last ends with end_action.

    Assumes check_waypoints and check_end_action passed. The plan's end_action values are
    the same strings as RouteSegment's.
    """
    route = Route()
    segment = RouteSegment()
    for wp in waypoints:
        segment.waypoints.append(wp)
        if not switches_map(wp):
            continue
        segment.end_action = RouteSegment.MAP_SWITCHING
        route.route_segments.append(segment)
        # The same spot in the new map: yasmin relocalizes onto it, then drives on from it.
        arrival = copy.deepcopy(wp)
        arrival.map_id = wp.new_map_id
        arrival.pose = copy.deepcopy(wp.new_map_pose)
        segment = RouteSegment(waypoints=[arrival])
    segment.end_action = end_action
    route.route_segments.append(segment)
    return route


class NavplanProcessorNode(Node):

    def __init__(self):
        super().__init__('navplan_processor')

        self.declare_parameter('service_timeout_sec', 10.0)
        # Root of the map store (map_store: png/ local maps, c2/ maps synced from the C2).
        self.declare_parameter('maps_dir', '~/.htxgrrt/maps')
        # mapping_manager's latched JSON status; empty = no mapping gate
        self.declare_parameter('mapping_status_topic', '/mapping_manager/status')

        self._store = MapStore(str(self._param('maps_dir')))
        self._lock = threading.Lock()
        self._status = None
        self._mapping = False   # a slam_toolbox session is running
        self._docking = None    # DockingStatus of the current or last docking

        # /navigation_plan calls out to yasmin from inside its own callback. Mutually
        # exclusive for the inbound service so two plans can never interleave; reentrant for
        # the client and the status subscription so both stay deliverable while one is in
        # flight.
        self._srv_group = MutuallyExclusiveCallbackGroup()
        self._aux_group = ReentrantCallbackGroup()

        self.create_subscription(
            RobotMainStatus, '/robot_main_status', self._status_cb, 10,
            callback_group=self._aux_group)

        mapping_topic = str(self._param('mapping_status_topic'))
        if mapping_topic:
            self.create_subscription(
                String, mapping_topic, self._mapping_status_cb,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE),
                callback_group=self._aux_group)

        # Straight from goaway_docking: robot_main_status's copy is up to 200 ms old
        self.create_subscription(
            DockingStatus, '/docking_status', self._docking_cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE),
            callback_group=self._aux_group)

        self._execute_client = self.create_client(
            RouteTrigger, '/execute_route', callback_group=self._aux_group)

        self.create_service(
            NavigationPlanTrigger, '/navigation_plan', self._navigation_plan_cb,
            callback_group=self._srv_group)

        self.get_logger().info('navplan_processor ready on /navigation_plan')

    # -- helpers ---------------------------------------------------------------

    def _param(self, name):
        return self.get_parameter(name).value

    def _status_cb(self, msg):
        with self._lock:
            self._status = msg

    def _docking_cb(self, msg):
        with self._lock:
            self._docking = msg

    def _mapping_status_cb(self, msg):
        try:
            mapping = bool(json.loads(msg.data).get('mapping', False))
        except (ValueError, AttributeError):
            return
        with self._lock:
            self._mapping = mapping

    def _call_and_wait(self, client, request, what):
        """Returns (ok, result_or_message). The house idiom -- see localization_manager.

        Never spin_until_future_complete() here: this runs inside a callback, and the thread
        that would do the spinning is the one already blocked.
        """
        timeout = float(self._param('service_timeout_sec'))
        if not client.wait_for_service(timeout_sec=5.0):
            return False, f'{what} is not available'

        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            future.cancel()
            return False, f'{what} did not return within {timeout:.0f}s'

        result = future.result()
        if result is None:
            return False, f'{what} call failed'
        return True, result

    # -- validation ------------------------------------------------------------

    def _validate(self, plan):
        """Returns None if the plan may run, else the reason it may not."""
        if not plan.waypoints:
            return 'plan has no waypoints'

        with self._lock:
            status = self._status
            mapping = self._mapping
            docking = self._docking
        if mapping:
            return 'a mapping session is running; save or stop it first'
        reason = docking_refusal(docking)
        if reason is not None:
            return reason
        if status is None:
            return 'no robot_main_status yet; is goaway_quadruped_controller running?'

        if not status.current_map_id:
            return 'no map is loaded'

        if status.localization_status != RobotMainStatus.LOCALIZED:
            return f"robot is not localized (localization_status '{status.localization_status}')"

        reason = state_refusal(status.navigation_state)
        if reason is not None:
            return reason

        reason = check_end_action(plan.end_action, plan.waypoints)
        if reason is not None:
            return reason

        return check_waypoints(plan.waypoints, status.current_map_id, self._store.exists,
                               self._store.label)

    # -- /navigation_plan ------------------------------------------------------

    def _navigation_plan_cb(self, request, response):
        plan = request.navigation_plan

        reason = self._validate(plan)
        if reason is not None:
            response.success = False
            response.message = reason
            self.get_logger().warn(f'navplan {plan.navplan_id} rejected: {reason}')
            return response

        route = build_route(plan.waypoints, plan.end_action)
        ok, result = self._call_and_wait(
            self._execute_client, RouteTrigger.Request(navigation_plan=plan, route=route),
            '/execute_route')

        # yasmin re-checks its own state authoritatively, so it can still say no after our
        # checks passed -- our status snapshot is a 200ms mirror and can be a tick behind.
        if not ok:
            response.success = False
            response.message = result
            self.get_logger().error(f'navplan {plan.navplan_id} not dispatched: {result}')
            return response

        if not result.success:
            response.success = False
            response.message = result.message
            self.get_logger().warn(
                f'navplan {plan.navplan_id} refused by yasmin: {result.message}')
            return response

        response.success = True
        response.message = (f'navplan {plan.navplan_id} accepted ({len(plan.waypoints)} '
                            f'waypoints, {len(route.route_segments)} segments, ends '
                            f'{plan.end_action})')
        self.get_logger().info(response.message)
        return response


def main():
    rclpy.init()
    node = NavplanProcessorNode()
    # 3 threads: the inbound service blocks on the /execute_route response, which needs the
    # client callback delivered underneath it, with /robot_main_status still flowing.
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
