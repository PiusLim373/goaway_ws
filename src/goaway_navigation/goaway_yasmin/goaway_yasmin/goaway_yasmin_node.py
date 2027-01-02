#!/usr/bin/env python3
"""Navigation state machine for the goaway Go2.

   INITIALIZING --/c2_handshake succeeded--> UNLOCALIZED   (boot only)

localization_manager decides whether the robot knows where it is, nav2 can drive it, and
quadruped_controller arbitrates velocity -- this node is what sequences them, and the single
answer to "what is the robot allowed to do right now".

                  localization_status == localized
   UNLOCALIZED ------------------------------------> IDLE
        ^                                             |  /lichtblick_navgoal (IDLE only)
        |                                             |  or a route accepted by nav2
        |  localization_lost (cancels any goal)       v
        +----------------------------------------- NAVIGATING
        |                                          |    |    |
        |     succeeded --> the route's end_action: |    |    |
        |        idle -> IDLE, wait -> WAITING,     |    |    |
        |        station -> STATION, charge -> CHARGING   |    |
        |              aborted   --> NAVIGATION_FAILED -+    |
        |              canceled  --> CANCELED ---------------+
        +-- (IDLE, WAITING, CHARGING, CANCELED and NAVIGATION_FAILED take a new route)

   STATION --/station_release--> IDLE   (refuses routes; pause and teleop still work)

   NAVIGATING --segment ends map_switching--> MAP_SWITCHING --relocalized--> NAVIGATING
   MAP_SWITCHING --failed--> NAVIGATION_FAILED if still localized, else UNLOCALIZED

   /system_error non-empty, from ANY of those states --> ERROR --(it goes empty)--> IDLE

END ACTIONS. A route's last segment carries the plan's end_action, applied only on success. A
one-waypoint route the robot already stands on skips nav2 and applies it at once. STATION is
the task lock: it is held through UNLOCALIZED and ERROR (recovery returns to STATION) and
only /station_release clears it; a restart does too (INITIALIZING -> IDLE). CHARGING is a
placeholder for docking: it behaves like IDLE.

ERROR is the sensor-fault path: whatever publishes a non-empty /system_error (nothing in
goaway yet) cancels any active goal and refuses new ones until the flag clears. Unlike localization_lost it clears itself, so the normal case needs no
operator action. UNLOCALIZED is exempt -- ERROR exits to IDLE, which is only safe past the
localization gate.

Two ways in to NAVIGATING. A bare /lichtblick_navgoal is one pose, taken in IDLE only and
dropped anywhere else (never preempts). A route arrives on /execute_route from
navplan_processor, already validated and cut into one segment per map, and is REFUSED unless
the FSM is already waiting -- so it never preempts. Each segment is driven with
goThroughPoses. One ending map_switching hands over to
MAP_SWITCHING, which relocalizes onto the next segment's first waypoint through
localization_manager's /relocalize and drives on from there. A failed switch ends the route;
it never resumes on its own.

Progress is reported on /curr_navplan as accepted / executing / completed / cancelled /
errored, with the route and the segment under way on /curr_route and /curr_route_segment, and
the next waypoint (an index into the plan's waypoints) on /curr_navplan_progress.

INITIALIZING is the start state: it calls the robot agent's /c2_handshake until it succeeds
(at once when C2_BYPASS is set), so maps C2 syncs are in place before anything localizes. It is
only ever entered at boot.
This node is those topics' only writer, and only for plans it admitted: a refused plan is
answered on the service alone, so it can never overwrite a running plan in
robot_main_status's mirror.

/cancel_goal is a Trigger so it can say no: refused during MAP_SWITCHING, where the
relocalization cannot be interrupted, and "nothing to cancel" with nothing running. After
/cancel_goal, the caller MUST wait for /yasmin_state to read CANCELED before sending the next
goal or route.

IDLE, CANCELED, NAVIGATION_FAILED, WAITING and CHARGING are instances of one state class
differing only in the name they publish -- they are the same waiting behaviour, and keeping
them separate is what makes the viewer diagram show how the robot got there. All of them
drop to UNLOCALIZED whenever localization_status is not localized, so a failed relocalize
cannot leave the robot
waiting for goals without a fix.

THREADING. Two nodes are in play and they are spun completely differently:

  * YasminNode is a singleton that runs its own MultiThreadedExecutor in a background
    thread, so its subscription and service callbacks fire concurrently with FSM execution.
  * BasicNavigator is ITSELF a Node, and every one of its methods calls
    rclpy.spin_until_future_complete(self, ...) on itself. It must never be added to an
    executor, and only one thread may ever call into it.

Hence the rule this file is built around: callbacks set flags, and every BasicNavigator call
happens on the single FSM execution thread. Calling navigator.cancelTask() straight from the
/cancel_goal callback is the obvious implementation and it is a race against the
isTaskComplete() poll in NavigatingState. /relocalize is called from the FSM thread too, and
YasminNode's executor completes its future.
"""

import math
import threading
import time

import rclpy
import yasmin
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from htxgrrt_msgs.msg import (DockingStatus, NavigationPlan, NavigationPlanProgress,
                              RobotMainStatus, Route, RouteSegment)
from htxgrrt_msgs.srv import RelocalizeTrigger, RouteTrigger
from yasmin import Blackboard, State, StateMachine
from yasmin_ros import set_ros_loggers
from yasmin_ros.yasmin_node import YasminNode
from yasmin_viewer import YasminViewerPub

# How long a blocked state waits per tick before re-checking rclpy.ok() and its cancel flag.
# Short enough that Ctrl-C is not swallowed for a noticeable time.
TICK_SEC = 0.2

# Bounded wait for nav2's action server. BasicNavigator.goToPose() would otherwise sit in
# `while not wait_for_server(timeout_sec=1.0)` forever, hanging the FSM with no way out.
NAV_SERVER_WAIT_SEC = 3.0

# One /relocalize call covers the map load, the best-effort cloud load and AMCL convergence.
RELOCALIZE_TIMEOUT_SEC = 60.0
# A C2 handshake may download maps; between failed tries INITIALIZING waits HANDSHAKE_RETRY_SEC.
HANDSHAKE_TIMEOUT_SEC = 90.0
HANDSHAKE_RETRY_SEC = 2.0

# localization_manager gates on robot_main_status, a 200 ms mirror of /yasmin_state. A
# /relocalize sent before the mirror catches up is refused as still navigating.
MIRROR_WAIT_SEC = 2.0

# /relocalize answers on the service and reports localized on a topic, in either order.
LOCALIZED_WAIT_SEC = 2.0

LATCHED = QoSProfile(depth=1,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)

# States in which a route may be dispatched. Must agree with navplan_processor's own
# ACCEPTING_STATES; this one is authoritative because it reads the FSM directly rather than
# quadruped_controller's 200 ms mirror.
NAVPLAN_ACCEPTING_STATES = frozenset({
    RobotMainStatus.IDLE,
    RobotMainStatus.CANCELED,
    RobotMainStatus.NAVIGATION_FAILED,
    RobotMainStatus.WAITING,
    RobotMainStatus.CHARGING,
})


def docking_refusal(docking):
    """Why nothing may be driven during this DockingStatus (None: no docking so far), or None."""
    if docking is None or docking.status != DockingStatus.EXECUTING:
        return None
    return (f'docking {docking.docking_id} is running; wait for it or cancel it '
            '(/cancel_docking) first')


# A route's end_action -> the FSM outcome that lands in its state. Anything else ends idle.
END_OUTCOMES = {
    RouteSegment.IDLE: 'idle',
    RouteSegment.WAIT: 'wait',
    RouteSegment.STATION: 'station',
    RouteSegment.CHARGE: 'charge',
}
END_TRANSITIONS = {'idle': 'IDLE', 'wait': 'WAITING', 'station': 'STATION',
                   'charge': 'CHARGING'}

# "Already there" for a one-waypoint route: nav2's general_goal_checker tolerances.
XY_TOLERANCE_M = 0.25
YAW_TOLERANCE_RAD = 0.25
MAP_FRAME = 'map'
BASE_FRAME = 'base_footprint'


def yaw_of(pose):
    """Yaw of a Pose's orientation (rad)."""
    q = pose.orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def already_there(robot, goal, xy_tol, yaw_tol):
    """True when robot (x, y, yaw) or None is within tolerance of goal (a Pose)."""
    if robot is None:
        return False
    x, y, yaw = robot
    if math.hypot(goal.position.x - x, goal.position.y - y) > xy_tol:
        return False
    d = (yaw_of(goal) - yaw + math.pi) % (2.0 * math.pi) - math.pi
    return abs(d) <= yaw_tol


def end_outcome(route):
    """FSM outcome for a finished route (None = a bare navgoal): its last end_action."""
    if route is None or not route.route_segments:
        return 'idle'
    return END_OUTCOMES.get(route.route_segments[-1].end_action, 'idle')


class NavContext:
    """Everything the states share: the ROS interfaces, the navigator, and the flags.

    Flags are only ever mutated from callbacks under _lock and acted on from the FSM thread.
    Route progress (route, segment) belongs to the FSM thread alone.
    """

    def __init__(self):
        self.node = YasminNode.get_instance()
        # Never add this to an executor -- it spins itself inside every method.
        self.navigator = BasicNavigator()

        self._lock = threading.Lock()
        self._pending_goal = None
        self._localized = False
        self._lost = False
        self._cancel_requested = False
        # Non-empty is the fault, and the string is the reason. Empty means healthy.
        self._system_error = ''
        # Routes get their own slot rather than sharing _pending_goal, so a navgoal and a
        # route landing in the same tick cannot overwrite each other.
        self._pending_route = None   # (NavigationPlan, Route)
        self._active_navplan = None
        # What publish_state last published. The FSM thread is the only writer.
        self._state = ''
        # robot_main_status.navigation_state, the mirror localization_manager gates on.
        self._mirrored_state = ''
        # Lets a blocked state wake immediately on a new goal instead of waiting out its tick.
        self._wake = threading.Event()

        self._c2_status = ''
        self._docking = None    # DockingStatus of the current or last docking
        # STATION's task lock. Survives UNLOCALIZED and ERROR; cleared by /station_release.
        self._station = False

        self.route = None
        self.segment = 0
        # Plan index of each segment's waypoints[0] (for a later segment: the msw it starts
        # on), the plan's waypoint count, and the last progress index published.
        self._seg_starts = []
        self._wp_count = 0
        self._route_navplan_id = 0
        self._progress_index = None

        self._state_pub = self.node.create_publisher(String, '/yasmin_state', LATCHED)

        # TRANSIENT_LOCAL to match localization_manager's latched publisher. A volatile
        # subscriber connects fine but never receives the latched sample, so this node
        # would sit in UNLOCALIZED forever if it started after localization succeeded.
        self.node.create_subscription(
            String, '/localization_status', self._localization_status_cb, LATCHED)
        # robot_agent's handshake state, latched.
        self.node.create_subscription(String, '/c2_status', self._c2_status_cb, LATCHED)
        self.node.create_subscription(
            PoseStamped, '/lichtblick_navgoal', self._navgoal_cb, 10)
        # A fault monitor publishes this latched, so the same durability argument applies:
        # starting after a fault was raised must not look like a healthy system.
        self.node.create_subscription(
            String, '/system_error', self._system_error_cb, LATCHED)
        self.node.create_subscription(
            RobotMainStatus, '/robot_main_status', self._main_status_cb, 10)
        # goaway_docking drives the robot while it is executing: no goal or route then
        self.node.create_subscription(
            DockingStatus, '/docking_status', self._docking_cb, LATCHED)
        self.node.create_service(Trigger, '/cancel_goal', self._cancel_goal_cb)
        # Volatile, matching quadruped_controller's subscription.
        self._navplan_pub = self.node.create_publisher(NavigationPlan, '/curr_navplan', 10)
        # Latched so a viewer that connects mid-route still sees what is running.
        self._route_pub = self.node.create_publisher(Route, '/curr_route', LATCHED)
        self._segment_pub = self.node.create_publisher(
            RouteSegment, '/curr_route_segment', LATCHED)
        self._progress_pub = self.node.create_publisher(
            NavigationPlanProgress, '/curr_navplan_progress', LATCHED)
        # navplan_processor forwards validated routes here.
        self.node.create_service(RouteTrigger, '/execute_route', self._execute_route_cb)
        self._relocalize_cli = self.node.create_client(RelocalizeTrigger, '/relocalize')
        self.node.create_service(Trigger, '/station_release', self._station_release_cb)
        # Robot pose for the already-there check; YasminNode's executor spins the listener.
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self.node)
        self._handshake_cli = self.node.create_client(Trigger, '/c2_handshake')

    # -- callbacks: flags only, never a navigator call -------------------------

    def _localization_status_cb(self, msg):
        with self._lock:
            self._localized = (msg.data == RobotMainStatus.LOCALIZED)
            self._lost = (msg.data == RobotMainStatus.LOCALIZATION_LOST)
        self._wake.set()

    def _c2_status_cb(self, msg):
        with self._lock:
            self._c2_status = msg.data
        self._wake.set()

    def _docking_cb(self, msg):
        with self._lock:
            self._docking = msg

    def _navgoal_cb(self, msg):
        with self._lock:
            state = self._state
            docking = docking_refusal(self._docking)
            if state == RobotMainStatus.IDLE and docking is None:
                self._pending_goal = msg
        if docking is not None:
            yasmin.YASMIN_LOG_WARN(f'/lichtblick_navgoal dropped: {docking}')
            return
        if state != RobotMainStatus.IDLE:
            yasmin.YASMIN_LOG_WARN(f"/lichtblick_navgoal dropped: robot is '{state}' (idle only)")
            return
        self._wake.set()

    def _station_release_cb(self, request, response):
        with self._lock:
            held, self._station = self._station, False
        self._wake.set()
        response.success = True
        response.message = 'released from station' if held else 'not at a station'
        yasmin.YASMIN_LOG_INFO(f'/station_release: {response.message}')
        return response

    def _system_error_cb(self, msg):
        with self._lock:
            self._system_error = msg.data
        self._wake.set()

    def _main_status_cb(self, msg):
        with self._lock:
            self._mirrored_state = msg.navigation_state

    def _cancel_goal_cb(self, request, response):
        dropped = None
        with self._lock:
            state = self._state
            if state == RobotMainStatus.MAP_SWITCHING:
                reason = 'switching map; cancel once the next segment is under way'
            elif state == RobotMainStatus.NAVIGATING or self._active_navplan is not None:
                # Also covers a route taken for dispatch whose NAVIGATING is not published yet.
                reason = None
                self._cancel_requested = True
            elif self._pending_route is not None:
                reason = None
                dropped, self._pending_route = self._pending_route[0], None
            else:
                reason = 'nothing to cancel'
        self._wake.set()

        if dropped is not None:
            dropped.status = NavigationPlan.CANCELLED
            self._navplan_pub.publish(dropped)

        response.success = reason is None
        if reason is None:
            response.message = 'cancel requested'
            yasmin.YASMIN_LOG_INFO('/cancel_goal requested')
        else:
            response.message = reason
            yasmin.YASMIN_LOG_WARN(f'/cancel_goal refused: {reason}')
        return response

    def _execute_route_cb(self, request, response):
        """Admission control only -- stash and return; the FSM thread does the driving.

        Rejecting rather than holding is deliberate. A route parked until the state came good
        would fire on its own once localization returned, which is the behaviour
        clear_pending_goal() exists to prevent.
        """
        plan, route = request.navigation_plan, request.route
        with self._lock:
            state = self._state
            if not route.route_segments or not route.route_segments[0].waypoints:
                reason = 'route has no waypoints'
            elif docking_refusal(self._docking) is not None:
                reason = docking_refusal(self._docking)
            elif state == RobotMainStatus.STATION:
                reason = 'robot is at a station; release it (/station_release) first'
            elif state not in NAVPLAN_ACCEPTING_STATES:
                reason = f"robot is '{state}'; cancel the current goal first"
            elif self._pending_route is not None:
                # The slot holds one. Dispatch normally empties it within a tick, but it
                # blocks for NAV_SERVER_WAIT_SEC when nav2 is down -- long enough for a
                # second plan to land and silently replace the first.
                reason = (f'navplan {self._pending_route[0].navplan_id} is still waiting to '
                          f'be dispatched')
            elif self._active_navplan is not None:
                # Taken from the slot but the FSM has not published `navigating` yet, so the
                # state check above still passes.
                reason = f'navplan {self._active_navplan.navplan_id} is already in progress'
            else:
                reason = None
                # Published before the slot is filled, so the FSM cannot dispatch it and
                # publish `executing` ahead of this.
                plan.status = NavigationPlan.ACCEPTED
                self._navplan_pub.publish(plan)
                self._pending_route = (plan, route)
        self._wake.set()

        response.success = reason is None
        if reason is None:
            response.message = f'navplan {plan.navplan_id} queued for dispatch'
            yasmin.YASMIN_LOG_INFO(response.message)
        else:
            response.message = reason
            yasmin.YASMIN_LOG_WARN(f'navplan {plan.navplan_id} refused: {reason}')
        return response

    # -- FSM-thread helpers ----------------------------------------------------

    def publish_state(self, name):
        # Cached so /execute_route and /cancel_goal can gate on it. Single writer, this thread.
        with self._lock:
            self._state = name
        self._state_pub.publish(String(data=name))
        yasmin.YASMIN_LOG_INFO(f'yasmin_state -> {name}')

    def wait_tick(self):
        """Block up to TICK_SEC, returning early if a callback fired."""
        self._wake.wait(TICK_SEC)
        self._wake.clear()

    def c2_ready(self):
        with self._lock:
            return self._c2_status in (RobotMainStatus.C2_CONNECTED, RobotMainStatus.C2_BYPASSED)

    def c2_status(self):
        with self._lock:
            return self._c2_status

    def is_localized(self):
        with self._lock:
            return self._localized

    def hold_station(self):
        with self._lock:
            self._station = True

    def station_held(self):
        with self._lock:
            return self._station

    def robot_pose(self):
        """(x, y, yaw) of the robot in the map frame, or None without a transform."""
        try:
            t = self._tf.lookup_transform(MAP_FRAME, BASE_FRAME, Time()).transform
        except TransformException:
            return None
        q = t.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def finish_route(self):
        """Complete the route (or bare goal) and return the outcome its end_action names."""
        outcome = end_outcome(self.route)
        if outcome == 'station':
            # Held before COMPLETED goes out, so a release racing the arrival is not lost.
            self.hold_station()
        self.end_route(NavigationPlan.COMPLETED)
        yasmin.YASMIN_LOG_INFO(f'Goal reached; ends {outcome}')
        return outcome

    def localization_lost(self):
        with self._lock:
            return self._lost

    def system_error(self):
        """The current fault reason, or '' when healthy."""
        with self._lock:
            return self._system_error

    def take_goal(self):
        """Pop the pending goal, if any. Take-once: a goal is consumed, not re-read."""
        with self._lock:
            goal, self._pending_goal = self._pending_goal, None
            return goal

    def clear_pending_goal(self):
        with self._lock:
            self._pending_goal = None
            pending, self._pending_route = self._pending_route, None
        if pending is not None:
            # Already published as accepted; dropping it silently would leave that standing.
            plan = pending[0]
            plan.status = NavigationPlan.ERRORED
            self._navplan_pub.publish(plan)
            yasmin.YASMIN_LOG_WARN(f'navplan {plan.navplan_id} dropped before dispatch -> errored')

    def take_route(self):
        """Pop the pending (plan, route), if any, and mark the plan active. Take-once.

        Active from here rather than from dispatch, so /execute_route refuses a second plan
        while this one is still being handed to nav2.
        """
        with self._lock:
            pending, self._pending_route = self._pending_route, None
            if pending is not None:
                self._active_navplan = pending[0]
            return pending

    def publish_navplan_status(self, status):
        """Republish the active plan under a new status. No-op when none is active."""
        with self._lock:
            plan = self._active_navplan
            if plan is None:
                return
            plan.status = status
            if status not in (NavigationPlan.EXECUTING,):
                self._active_navplan = None
        self._navplan_pub.publish(plan)
        yasmin.YASMIN_LOG_INFO(f'navplan {plan.navplan_id} -> {status}')

    def start_route(self, route):
        self.route = route
        self.segment = 0
        with self._lock:
            plan = self._active_navplan
        self._route_navplan_id = plan.navplan_id if plan is not None else 0
        # A later segment starts on the copy of the previous one's last waypoint (the msw).
        starts, start = [], 0
        for seg in route.route_segments:
            starts.append(start)
            start += len(seg.waypoints) - 1
        self._seg_starts = starts
        last = route.route_segments[-1]
        self._wp_count = starts[-1] + len(last.waypoints) if route.route_segments else 0
        self._progress_index = None
        self._route_pub.publish(route)

    def end_route(self, status):
        """Report the plan's final status and forget the route. No-op without a route."""
        self.publish_navplan_status(status)
        if self.route is not None:
            self.publish_progress(-1)
        self.route = None
        self.segment = 0

    def publish_progress(self, index):
        """Publish the next waypoint's plan index (-1 = none), only when it changes."""
        if index == self._progress_index:
            return
        self._progress_index = index
        self._progress_pub.publish(NavigationPlanProgress(
            navplan_id=self._route_navplan_id, waypoint_index=index,
            waypoint_count=self._wp_count))

    def update_progress(self):
        """Follow nav2's poses-remaining feedback for the segment under way."""
        if self.route is None or not self._seg_starts:
            return
        feedback = self.navigator.getFeedback()
        remaining = getattr(feedback, 'number_of_poses_remaining', None)
        if remaining is None:
            return
        seg = self.route.route_segments[self.segment]
        first = 1 if self.segment > 0 else 0
        sent = len(seg.waypoints) - first
        done = min(max(sent - int(remaining), 0), sent)
        self.publish_progress(self._seg_starts[self.segment] + first + done)

    def route_continues(self):
        """True when the segment just finished hands over to a map switch."""
        return (self.route is not None
                and self.route.route_segments[self.segment].end_action
                == RouteSegment.MAP_SWITCHING
                and self.segment + 1 < len(self.route.route_segments))

    def dispatch_segment(self, index):
        """Send route segment `index` to nav2: 'ok', 'empty', 'unavailable' or 'rejected'.

        Always goThroughPoses, even for one waypoint, so there is a single path to reason
        about. Waypoint poses carry no frame of their own and the whole system works in map.
        """
        segment = self.route.route_segments[index]
        self.segment = index
        self._segment_pub.publish(segment)
        # After a switch the robot stands on waypoints[0]; it was the relocalize pose.
        waypoints = segment.waypoints[1:] if index > 0 else segment.waypoints
        if not waypoints:
            return 'empty'

        if not self.nav_server_ready(self.navigator.nav_through_poses_client):
            yasmin.YASMIN_LOG_ERROR('NavigateThroughPoses action server unavailable')
            return 'unavailable'

        stamp = self.node.get_clock().now().to_msg()
        poses = []
        for wp in waypoints:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = stamp
            ps.pose = wp.pose
            poses.append(ps)

        # Same trap as goToPose: goal_handle is overwritten before `accepted` is checked, so
        # a rejection must put the old one back or a later cancel stops the wrong handle.
        prev_handle = self.navigator.goal_handle
        if not self.navigator.goThroughPoses(poses):
            self.navigator.goal_handle = prev_handle
            yasmin.YASMIN_LOG_WARN(f'nav2 rejected route segment {index}')
            return 'rejected'
        # BasicNavigator keeps the last goal's feedback; the old segment's count would show.
        self.navigator.feedback = None
        yasmin.YASMIN_LOG_INFO(
            f"route segment {index} on '{segment.waypoints[0].map_id}': "
            f'{len(poses)} waypoints')
        if index < len(self._seg_starts):
            self.publish_progress(self._seg_starts[index] + (1 if index > 0 else 0))
        return 'ok'

    def relocalize(self, map_id, pose):
        """Load map_id and seed pose on it through localization_manager. (ok, message)."""
        if not self._relocalize_cli.wait_for_service(timeout_sec=NAV_SERVER_WAIT_SEC):
            return False, '/relocalize is not available'

        request = RelocalizeTrigger.Request()
        request.map_id = map_id
        request.initial_pose.header.frame_id = 'map'
        request.initial_pose.header.stamp = self.node.get_clock().now().to_msg()
        # Zero covariance: localization_manager substitutes its default particle spread.
        request.initial_pose.pose.pose = pose

        future = self._relocalize_cli.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        deadline = time.monotonic() + RELOCALIZE_TIMEOUT_SEC
        while not done.wait(TICK_SEC):
            if not rclpy.ok() or time.monotonic() > deadline:
                future.cancel()
                return False, (f'/relocalize did not return within '
                               f'{RELOCALIZE_TIMEOUT_SEC:.0f}s')

        result = future.result()
        if result is None:
            return False, '/relocalize call failed'
        return result.success, result.message

    def c2_handshake(self):
        """Ask robot_agent for the C2 handshake. (ok, message)."""
        if not self._handshake_cli.wait_for_service(timeout_sec=NAV_SERVER_WAIT_SEC):
            return False, '/c2_handshake is not available'
        future = self._handshake_cli.call_async(Trigger.Request())
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        deadline = time.monotonic() + HANDSHAKE_TIMEOUT_SEC
        while not done.wait(TICK_SEC):
            if not rclpy.ok() or time.monotonic() > deadline:
                future.cancel()
                return False, (f'/c2_handshake did not return within '
                               f'{HANDSHAKE_TIMEOUT_SEC:.0f}s')
        result = future.result()
        if result is None:
            return False, '/c2_handshake call failed'
        return result.success, result.message

    def wait_not_navigating(self):
        """Wait, bounded, for the mirror to move off `navigating` (`paused` counts)."""
        deadline = time.monotonic() + MIRROR_WAIT_SEC
        while rclpy.ok() and time.monotonic() < deadline:
            with self._lock:
                if self._mirrored_state != RobotMainStatus.NAVIGATING:
                    return
            time.sleep(0.05)

    def wait_localized(self):
        deadline = time.monotonic() + LOCALIZED_WAIT_SEC
        while rclpy.ok() and time.monotonic() < deadline and not self.is_localized():
            time.sleep(0.05)

    def cancel_requested(self):
        with self._lock:
            return self._cancel_requested

    def clear_cancel(self):
        with self._lock:
            self._cancel_requested = False

    def nav_server_ready(self, client):
        return client.wait_for_server(timeout_sec=NAV_SERVER_WAIT_SEC)


class InitializingState(State):
    """Boot: the C2 handshake (or its bypass) before anything localizes."""

    def __init__(self, ctx):
        super().__init__(['ready'])
        self.ctx = ctx
        self.set_description(
            'Calls /c2_handshake (robot_agent: C2 handshake, maps synced) until it succeeds; '
            'answers at once when bypassed. Entered once, at startup.')

    def execute(self, blackboard: Blackboard) -> str:
        self.ctx.publish_state(RobotMainStatus.INITIALIZING)
        last = None
        while rclpy.ok() and not self.is_canceled():
            ok, message = self.ctx.c2_handshake()
            if message != last:
                yasmin.YASMIN_LOG_INFO(f'C2 handshake: {message}')
                last = message
            if ok:
                break
            deadline = time.monotonic() + HANDSHAKE_RETRY_SEC
            while rclpy.ok() and not self.is_canceled() and time.monotonic() < deadline:
                self.ctx.wait_tick()
        # Goals sent before the handshake are stale.
        self.ctx.clear_pending_goal()
        return 'ready'


class UnlocalizedState(State):
    """Waits for localization_manager to report a successful fix."""

    def __init__(self, ctx):
        super().__init__(['localized', 'station'])
        self.ctx = ctx
        self.set_description(
            'Holds until /localization_status reports localized. Entered at startup and '
            'again whenever localization is lost.')

    def execute(self, blackboard: Blackboard) -> str:
        # A route admitted just before localization was lost will never run; report it now
        # rather than on the next IDLE entry.
        self.ctx.clear_pending_goal()
        self.ctx.publish_state(RobotMainStatus.UNLOCALIZED)
        while rclpy.ok() and not self.is_canceled():
            if self.ctx.is_localized():
                return 'station' if self.ctx.station_held() else 'localized'
            self.ctx.wait_tick()
        return 'localized'


class WaitForGoalState(State):
    """The idle behaviour, instantiated three times under different names.

    IDLE, CANCELED and NAVIGATION_FAILED differ only in what they publish -- what the robot
    is doing (waiting for a goal) is identical.
    """

    def __init__(self, ctx, state_name):
        super().__init__(['goal_accepted', 'localization_lost', 'system_error',
                          *END_TRANSITIONS])
        self.ctx = ctx
        self.state_name = state_name
        self.set_description(
            f'Publishes "{state_name}" and waits for /lichtblick_navgoal or a route. Forwards '
            'it to nav2; falls back to UNLOCALIZED when not localized, or to ERROR on '
            '/system_error.')

    def execute(self, blackboard: Blackboard) -> str:
        # NAVIGATING now consumes goals itself, so what is left here arrived during
        # cancellation or while UNLOCALIZED. Both are stale; dropping them is what keeps
        # the robot from silently starting a second navigation on entry.
        # Cleared BEFORE the state is published: every state entering here refuses routes,
        # so none can be admitted until then, and none admitted after it gets wiped here.
        self.ctx.clear_pending_goal()
        # A cancel that raced the previous goal's finish must not cancel the next one.
        self.ctx.clear_cancel()
        self.ctx.publish_state(self.state_name)

        while rclpy.ok() and not self.is_canceled():
            # Any status but localized, not just localization_lost: a failed relocalize
            # reports `failed`, and goals must not be taken without a fix.
            if not self.ctx.is_localized():
                yasmin.YASMIN_LOG_WARN('Not localized while waiting for a goal')
                return 'localization_lost'

            # Checked here too, not just in NAVIGATING: a sensor feed that has died must
            # stop a NEW goal being dispatched into a costmap with nothing in it.
            reason = self.ctx.system_error()
            if reason:
                yasmin.YASMIN_LOG_ERROR(f'System error while waiting for a goal: {reason}')
                return 'system_error'

            # Routes are only ever started from here -- /execute_route refuses one unless
            # the FSM is already in a waiting state, so NAVIGATING never sees one arrive.
            pending = self.ctx.take_route()
            if pending is not None:
                outcome = self._start_route(pending[1])
                if outcome is not None:
                    return outcome

            goal = self.ctx.take_goal()
            if goal is None:
                self.ctx.wait_tick()
                continue

            if not self.ctx.nav_server_ready(self.ctx.navigator.nav_to_pose_client):
                # Staying put rather than hanging: goToPose() would block forever here.
                yasmin.YASMIN_LOG_ERROR(
                    'NavigateToPose action server unavailable -- is nav2 running? '
                    'Dropping this goal.')
                continue

            if self.ctx.navigator.goToPose(goal):
                return 'goal_accepted'
            # Rejected goals loop rather than self-transitioning, so the state name is not
            # republished for a non-event.
            yasmin.YASMIN_LOG_WARN('nav2 rejected the goal; still waiting')

        return 'localization_lost'

    def _start_route(self, route):
        """Dispatch the route's first segment: the outcome to take, or None to keep waiting.

        A one-waypoint route the robot already stands on skips nav2 and ends at once.
        """
        self.ctx.start_route(route)
        segs = route.route_segments
        if len(segs) == 1 and len(segs[0].waypoints) == 1 and already_there(
                self.ctx.robot_pose(), segs[0].waypoints[0].pose, XY_TOLERANCE_M,
                YAW_TOLERANCE_RAD):
            yasmin.YASMIN_LOG_INFO("Already at the route's only waypoint; skipping nav2")
            self.ctx.publish_navplan_status(NavigationPlan.EXECUTING)
            return self.ctx.finish_route()
        result = self.ctx.dispatch_segment(0)
        if result == 'ok':
            self.ctx.publish_navplan_status(NavigationPlan.EXECUTING)
            return 'goal_accepted'
        if result == 'rejected':
            yasmin.YASMIN_LOG_WARN('nav2 rejected the route; still waiting')
            self.ctx.end_route(NavigationPlan.REJECTED)
        else:
            yasmin.YASMIN_LOG_ERROR('Route not dispatched; dropping it')
            self.ctx.end_route(NavigationPlan.ERRORED)
        return None


class ChargingState(WaitForGoalState):
    """CHARGING: the IDLE behaviour plus a dummy charge, until charger docking exists."""

    def __init__(self, ctx):
        super().__init__(ctx, RobotMainStatus.CHARGING)
        self.set_description(
            'Reached a charger: dummy charge (no docking yet). Takes a new route like IDLE.')

    def execute(self, blackboard: Blackboard) -> str:
        yasmin.YASMIN_LOG_INFO('Charging (dummy: no docking yet)')
        return super().execute(blackboard)


class StationState(State):
    """At a station doing a task: refuses routes and goals until /station_release."""

    def __init__(self, ctx):
        super().__init__(['released', 'localization_lost', 'system_error'])
        self.ctx = ctx
        self.set_description(
            'Publishes "station" and refuses routes until /station_release (-> IDLE). Pause '
            'and teleop still work. The hold survives UNLOCALIZED and ERROR.')

    def execute(self, blackboard: Blackboard) -> str:
        self.ctx.clear_pending_goal()
        self.ctx.clear_cancel()
        if not self.ctx.station_held():
            return 'released'
        self.ctx.publish_state(RobotMainStatus.STATION)
        while rclpy.ok() and not self.is_canceled():
            if not self.ctx.station_held():
                yasmin.YASMIN_LOG_INFO('Released from station')
                return 'released'
            if not self.ctx.is_localized():
                yasmin.YASMIN_LOG_WARN('Not localized at a station; holding the station')
                return 'localization_lost'
            reason = self.ctx.system_error()
            if reason:
                yasmin.YASMIN_LOG_ERROR(f'System error at a station: {reason}')
                return 'system_error'
            self.ctx.wait_tick()
        return 'released'


class SystemErrorState(State):
    """Holds while /system_error is raised, refusing goals until it clears.

    Unlike UNLOCALIZED this clears itself: the fault monitor lifts the flag once the fault
    stops reporting, so no operator action is needed in the normal case.
    """

    def __init__(self, ctx):
        super().__init__(['recovered', 'station', 'localization_lost'])
        self.ctx = ctx
        self.set_description(
            'Publishes "error" and holds until /system_error goes empty. Any goal that '
            'arrives meanwhile is dropped.')

    def execute(self, blackboard: Blackboard) -> str:
        self.ctx.publish_state(RobotMainStatus.ERROR)
        # Same rule as WaitForGoalState: a goal that arrived during the fault is stale.
        self.ctx.clear_pending_goal()

        while rclpy.ok() and not self.is_canceled():
            if self.ctx.localization_lost():
                return 'localization_lost'
            if not self.ctx.system_error():
                yasmin.YASMIN_LOG_INFO('System error cleared')
                return 'station' if self.ctx.station_held() else 'recovered'
            self.ctx.wait_tick()

        return 'recovered'


class NavigatingState(State):
    """Drives one nav2 goal or route segment to completion, or cancels it."""

    def __init__(self, ctx):
        super().__init__(
            [*END_TRANSITIONS, 'map_switch', 'aborted', 'canceled', 'localization_lost',
             'system_error'])
        self.ctx = ctx
        self.set_description(
            "Polls the active nav2 goal; on success lands in the route's end_action state. "
            'Cancels on /cancel_goal, lost localization or /system_error, and reports the '
            'reason. A route segment ending map_switching hands over to MAP_SWITCHING.')

    def execute(self, blackboard: Blackboard) -> str:
        self.ctx.publish_state(RobotMainStatus.NAVIGATING)

        # Why we cancelled decides the outcome: a cancel caused by lost localization must
        # land in UNLOCALIZED, not CANCELED, even though nav2 reports both as CANCELED.
        cancel_reason = None
        # Captured when the fault is seen, not read back afterwards -- the flag can clear
        # while nav2 is still winding the goal down, which would log an empty reason.
        error_text = ''

        while rclpy.ok():
            if cancel_reason is None:
                if self.ctx.localization_lost():
                    cancel_reason = 'localization_lost'
                # Ahead of the cancel check so a concurrent operator cancel does not mask
                # the fault -- the robot stops either way, but the reason is what the
                # operator needs to see.
                elif self.ctx.system_error():
                    cancel_reason = 'system_error'
                    error_text = self.ctx.system_error()
                elif self.ctx.cancel_requested() or self.is_canceled():
                    cancel_reason = 'canceled'
                if cancel_reason is not None:
                    yasmin.YASMIN_LOG_INFO(f'Cancelling nav2 goal ({cancel_reason})')
                    self.ctx.navigator.cancelTask()

            # Navgoals are taken in IDLE only; one left over from the same tick is stale.
            if self.ctx.take_goal() is not None:
                yasmin.YASMIN_LOG_WARN('/lichtblick_navgoal dropped: already navigating')

            # Spins internally with timeout_sec=0.10, so this call IS the loop pace.
            if self.ctx.navigator.isTaskComplete():
                break
            self.ctx.update_progress()

        result = self.ctx.navigator.getResult()

        if cancel_reason == 'localization_lost':
            yasmin.YASMIN_LOG_WARN('Localization lost mid-goal; goal cancelled')
            self.ctx.end_route(NavigationPlan.ERRORED)
            return 'localization_lost'
        if cancel_reason == 'system_error':
            yasmin.YASMIN_LOG_ERROR(f'System error mid-goal; goal cancelled: {error_text}')
            self.ctx.end_route(NavigationPlan.ERRORED)
            return 'system_error'
        if result == TaskResult.SUCCEEDED:
            if self.ctx.route_continues():
                yasmin.YASMIN_LOG_INFO(f'Route segment {self.ctx.segment} reached')
                return 'map_switch'
            return self.ctx.finish_route()
        if result == TaskResult.CANCELED:
            yasmin.YASMIN_LOG_INFO('Goal canceled')
            self.ctx.end_route(NavigationPlan.CANCELLED)
            return 'canceled'
        # FAILED and UNKNOWN both mean "did not get there and was not cancelled".
        yasmin.YASMIN_LOG_WARN(f'Goal did not complete: {result}')
        self.ctx.end_route(NavigationPlan.ERRORED)
        return 'aborted'


class MapSwitchingState(State):
    """Relocalizes onto the next route segment's map, then drives that segment."""

    def __init__(self, ctx):
        super().__init__(
            ['switched', *END_TRANSITIONS, 'canceled', 'failed', 'localization_lost',
             'system_error'])
        self.ctx = ctx
        self.set_description(
            'Stopped at a map-switch waypoint: /relocalize onto the next map, then dispatch '
            'the next segment. A failure ends the route. /cancel_goal is refused here.')

    def execute(self, blackboard: Blackboard) -> str:
        # A cancel accepted while the segment was finishing still ends the route here.
        if self.ctx.cancel_requested():
            yasmin.YASMIN_LOG_INFO('Route cancelled at a map switch')
            self.ctx.end_route(NavigationPlan.CANCELLED)
            return 'canceled'

        self.ctx.publish_state(RobotMainStatus.MAP_SWITCHING)
        # Navgoals are not taken here; one left pending would preempt the next segment.
        self.ctx.clear_pending_goal()

        target = self.ctx.route.route_segments[self.ctx.segment + 1].waypoints[0]
        self.ctx.wait_not_navigating()
        yasmin.YASMIN_LOG_INFO(f"Switching to map '{target.map_id}'")
        ok, message = self.ctx.relocalize(target.map_id, target.pose)

        reason = self.ctx.system_error()
        if reason:
            yasmin.YASMIN_LOG_ERROR(f'System error during the map switch: {reason}')
            self.ctx.end_route(NavigationPlan.ERRORED)
            return 'system_error'
        if not ok:
            yasmin.YASMIN_LOG_ERROR(f'Map switch failed: {message}')
            self.ctx.end_route(NavigationPlan.ERRORED)
            # A refused or failed map load changes nothing; a failed convergence leaves the
            # new map loaded without a fix.
            return 'failed' if self.ctx.is_localized() else 'localization_lost'

        yasmin.YASMIN_LOG_INFO(message)
        self.ctx.wait_localized()
        self.ctx.clear_pending_goal()
        result = self.ctx.dispatch_segment(self.ctx.segment + 1)
        if result == 'ok':
            return 'switched'
        if result == 'empty':
            # The route ended on the map-switch waypoint itself.
            yasmin.YASMIN_LOG_INFO('Route completed on the new map')
            return self.ctx.finish_route()
        self.ctx.end_route(NavigationPlan.ERRORED)
        return 'failed'


def main():
    rclpy.init()
    set_ros_loggers()

    ctx = NavContext()

    sm = StateMachine(outcomes=['shutdown'], handle_sigint=True)
    sm.set_description('goaway navigation state machine: localization gate, goal and route '
                       'dispatch, map switching, and nav2 outcome routing.')

    idle_transitions = {
        'goal_accepted': 'NAVIGATING',
        'localization_lost': 'UNLOCALIZED',
        'system_error': 'ERROR',
        **END_TRANSITIONS,
    }

    sm.add_state('INITIALIZING', InitializingState(ctx),
                 transitions={'ready': 'UNLOCALIZED'})
    sm.add_state('UNLOCALIZED', UnlocalizedState(ctx),
                 transitions={'localized': 'IDLE', 'station': 'STATION'})
    sm.add_state('IDLE', WaitForGoalState(ctx, RobotMainStatus.IDLE),
                 transitions=idle_transitions)
    sm.add_state('CANCELED', WaitForGoalState(ctx, RobotMainStatus.CANCELED),
                 transitions=idle_transitions)
    sm.add_state('NAVIGATION_FAILED',
                 WaitForGoalState(ctx, RobotMainStatus.NAVIGATION_FAILED),
                 transitions=idle_transitions)
    sm.add_state('WAITING', WaitForGoalState(ctx, RobotMainStatus.WAITING),
                 transitions=idle_transitions)
    sm.add_state('CHARGING', ChargingState(ctx), transitions=idle_transitions)
    sm.add_state('STATION', StationState(ctx),
                 transitions={
                     'released': 'IDLE',
                     'localization_lost': 'UNLOCALIZED',
                     'system_error': 'ERROR',
                 })
    # Back to IDLE, not to wherever we came from: ERROR is only reachable from states that
    # are already past the localization gate, so IDLE is always a safe landing.
    sm.add_state('ERROR', SystemErrorState(ctx),
                 transitions={
                     'recovered': 'IDLE',
                     'station': 'STATION',
                     'localization_lost': 'UNLOCALIZED',
                 })
    sm.add_state('NAVIGATING', NavigatingState(ctx),
                 transitions={
                     **END_TRANSITIONS,
                     'map_switch': 'MAP_SWITCHING',
                     'aborted': 'NAVIGATION_FAILED',
                     'canceled': 'CANCELED',
                     'localization_lost': 'UNLOCALIZED',
                     'system_error': 'ERROR',
                 })
    sm.add_state('MAP_SWITCHING', MapSwitchingState(ctx),
                 transitions={
                     'switched': 'NAVIGATING',
                     **END_TRANSITIONS,
                     'canceled': 'CANCELED',
                     'failed': 'NAVIGATION_FAILED',
                     'localization_lost': 'UNLOCALIZED',
                     'system_error': 'ERROR',
                 })
    sm.set_start_state('INITIALIZING')

    YasminViewerPub(sm, 'GOAWAY_NAV')

    try:
        yasmin.YASMIN_LOG_INFO(sm())
    except Exception as e:  # noqa: BLE001 -- report and shut down cleanly
        yasmin.YASMIN_LOG_WARN(str(e))

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
