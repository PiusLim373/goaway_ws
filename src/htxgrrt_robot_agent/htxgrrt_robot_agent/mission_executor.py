#!/usr/bin/env python3
"""
The mission executor node: runs C2's missions on the robot, connected or not.

The logic is mission_core, a copy of htxgrrt_c2/src/mission_core (devops/sync_mission_core.sh
there makes it); this node gives it the robot.

    /mission_executor/command   htxgrrt_msgs/StringTrigger, {"op", "mission_id", ...}: robot_agent
    /mission_executor/ack       std_msgs/String, {"mission_id", "seq"}: C2 has saved up to seq
    /mission_executor/report    std_msgs/String, the mission as it is now: robot_agent -> C2

Reaches C2 only through robot_agent (/robot_agent/link, capture, upload). Stopping, pausing and
video analytics (/cancel_goal, quadruped_pause, /va_manager/*) work without C2.

Reads MISSIONS_DIR and ROBOT_SKILLS (va, sound) from the environment (bootup.env).
"""

from concurrent.futures import Future, TimeoutError as FutureTimeout
import json
import os
from pathlib import Path
import threading
import time

from htxgrrt_msgs.msg import RobotMainStatus
from htxgrrt_msgs.srv import StringTrigger
from htxgrrt_robot_agent.commands import parse_skills
from mission_core.executor import LIVE, MissionExecutor
from mission_core.store import Store
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)
TICK_SEC = 0.2
COMMAND_WAIT_SEC = 8.0      # below robot_agent's, which is below C2's
SERVICE_TIMEOUT_SEC = 5.0
UPLOAD_TIMEOUT_SEC = 70.0
THREADS = 8                 # commands that wait must not keep the tick from running


def answered(result):
    f = Future()
    f.set_result(result)
    return f


class MissionExecutorNode(Node):
    """Also the robot (pose, nav, photos, ...) and the link (online, report, ...) of the core."""

    def __init__(self):
        super().__init__('mission_executor')
        text = lambda name, default: str(  # noqa: E731
            self.declare_parameter(name, default).value)
        missions_dir = text('missions_dir', os.environ.get('MISSIONS_DIR')
                            or '~/.htxgrrt/missions')
        try:
            skills = parse_skills(text('skills', os.environ.get('ROBOT_SKILLS', 'va')))
        except ValueError as exc:
            self.get_logger().error(f'ROBOT_SKILLS ignored: {exc}')
            skills = ()
        self._capture_timeout = float(self.declare_parameter('capture_timeout_sec', 30.0).value)

        self._lock = threading.Lock()
        self._waiting = []          # (deadline, out, read, rclpy future, client)
        self._status = None
        self._va_on = None
        self._online = False

        group = ReentrantCallbackGroup()
        client = lambda kind, name: self.create_client(  # noqa: E731
            kind, name, callback_group=group)
        self._capture = client(StringTrigger, text('capture_service', '/robot_agent/capture'))
        self._upload = client(StringTrigger, text('upload_service', '/robot_agent/upload'))
        self._va_set = client(StringTrigger, text('va_set_service', '/va_manager/set'))
        self._cancel = client(Trigger, text('cancel_service', '/cancel_goal'))
        self._pause = client(
            SetBool, text('pause_service', '/goaway_quadruped_controller/quadruped_pause'))
        self._report_pub = self.create_publisher(
            String, text('report_topic', '/mission_executor/report'), LATCHED)
        # Whether a mission is open, also without C2 (reports only go out while linked)
        self._active_pub = self.create_publisher(
            Bool, text('active_topic', '/mission_executor/active'), LATCHED)
        self._active = None

        store = Store(missions_dir)
        try:
            store.root.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            self.get_logger().error(f'no missions folder: {exc}')
        if not os.access(store.root, os.W_OK):
            self.get_logger().error(
                f'{store.root} is not writable: missions will be refused. Create it on the robot '
                'before starting the container, as its user')
        self.core = MissionExecutor(self, self, store, skills)
        self._say_active()

        listen = lambda kind, name, fn, qos: self.create_subscription(  # noqa: E731
            kind, name, fn, qos, callback_group=group)
        listen(RobotMainStatus, text('status_topic', '/robot_main_status'), self._on_status, 10)
        listen(Bool, text('link_topic', '/robot_agent/link'), self._on_link, LATCHED)
        listen(String, text('va_status_topic', '/va_manager/status'), self._on_va_status, LATCHED)
        listen(String, text('va_anomaly_topic', '/va_manager/anomaly'), self._on_anomaly, 10)
        listen(String, text('ack_topic', '/mission_executor/ack'), self._on_ack, 10)
        self.create_service(StringTrigger, text('command_service', '/mission_executor/command'),
                            self._command_cb, callback_group=group)
        self.create_timer(TICK_SEC, self._tick, callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(
            f'missions in {missions_dir}, skills: {", ".join(skills) or "none"}')

    # -- in ---------------------------------------------------------------------------

    def _tick(self):
        now = time.monotonic()
        with self._lock:
            late = [w for w in self._waiting if w[0] < now]
        for _deadline, out, read, asked, client in late:
            client.remove_pending_request(asked)
            self._settle(out, read, False, f'no answer from {client.srv_name}')
        self.core.tick()
        self._say_active()

    def _say_active(self):
        m = self.core.view()
        active = m is not None and m['state'] in LIVE
        if active != self._active:
            self._active = active
            self._active_pub.publish(Bool(data=active))

    def _command_cb(self, request, response):
        try:
            args = json.loads(request.data)
            op = args.pop('op')
        except (ValueError, KeyError, AttributeError, TypeError) as exc:
            response.success, response.message = False, f'bad mission command: {exc!r}'
            return response
        try:
            ok, message = self.core.command(op, args).result(COMMAND_WAIT_SEC)
        except FutureTimeout:
            ok, message = False, f'{op} is taking too long'
        response.success, response.message = bool(ok), str(message)
        return response

    def _json(self, msg, what):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                raise ValueError('not an object')
            return data
        except ValueError as exc:
            self.get_logger().warn(f'bad {what} ignored: {exc}')
            return None

    def _on_ack(self, msg):
        data = self._json(msg, 'ack')
        if data and isinstance(data.get('seq'), int):
            self.core.ack(data.get('mission_id'), data['seq'])

    def _on_anomaly(self, msg):
        data = self._json(msg, 'anomaly')
        if data:
            self.core.anomaly(data)

    def _on_va_status(self, msg):
        data = self._json(msg, 'video analytics status')
        if data:
            self._va_on = bool(data.get('on'))

    def _on_status(self, msg):
        self._status = msg

    def _on_link(self, msg):
        self._online = msg.data

    # -- asking the robot's services ------------------------------------------------------

    def _settle(self, out, read, ok, message):
        with self._lock:
            self._waiting = [w for w in self._waiting if w[1] is not out]
            if not out.done():
                out.set_result(read(ok, message))

    def _ask(self, client, request, timeout=SERVICE_TIMEOUT_SEC, read=lambda *result: result):
        """Call a service: a future of read(ok, message), done after timeout at the latest."""
        if not client.service_is_ready():
            return answered(read(False, f'{client.srv_name} is not available'))
        out = Future()
        asked = client.call_async(request)
        with self._lock:
            self._waiting.append((time.monotonic() + timeout, out, read, asked, client))

        def on_done(f):
            try:
                res = f.result()
                ok, message = bool(res.success), res.message
            except Exception as exc:  # noqa: B902  whatever the call raised
                ok, message = False, f'{client.srv_name} failed: {exc}'
            self._settle(out, read, ok, message)
        asked.add_done_callback(on_done)
        return out

    # -- the core's robot -----------------------------------------------------------------

    def pose(self):
        st = self._status
        if st is None or not st.current_map_id:
            return None
        p = st.pose.position
        return {'map': st.current_map_id, 'x': p.x, 'y': p.y}

    def nav(self):
        st = self._status
        if st is None:
            return {'navplan_id': 0, 'status': '', 'paused': True}
        return {'navplan_id': st.current_navplan_id, 'status': st.current_navplan_status,
                'paused': st.is_paused}

    def va_on(self):
        return self._va_on

    def photos(self, folder):
        def count(ok, message):
            return ok, message, sum(1 for p in Path(folder).glob('*.*')) if ok else 0
        return self._ask(self._capture,
                         StringTrigger.Request(data=json.dumps({'folder': str(folder)})),
                         self._capture_timeout, count)

    def va(self, on, detect):
        return self._ask(self._va_set, StringTrigger.Request(
            data=json.dumps({'on': on, 'detect': list(detect)})))

    def sound(self, on, clip, play):
        return answered((False, 'this robot has no sound player'))

    def stop(self):
        return self._ask(self._cancel, Trigger.Request())

    def pause(self, on):
        return self._ask(self._pause, SetBool.Request(data=on))

    # -- the core's link to C2 --------------------------------------------------------------

    def online(self):
        return self._online

    def report(self, data):
        self._report_pub.publish(String(data=json.dumps(data)))

    def upload(self, mission_id, key, folder, at, pose):
        body = {'mission_id': mission_id, 'key': key, 'folder': str(folder), 'at': at,
                'pose': pose}
        return self._ask(self._upload, StringTrigger.Request(data=json.dumps(body)),
                         UPLOAD_TIMEOUT_SEC,
                         lambda _ok, how: how if how in ('saved', 'refused') else 'retry')


def main():
    rclpy.init()
    node = MissionExecutorNode()
    executor = MultiThreadedExecutor(num_threads=THREADS)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
