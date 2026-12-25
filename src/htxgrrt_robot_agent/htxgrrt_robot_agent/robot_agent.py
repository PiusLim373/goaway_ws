#!/usr/bin/env python3
"""
The robot side of the C2 link (htxgrrt_c2/c2_revamp.md section 4).

    /c2_handshake   std_srvs/Trigger: goaway_yasmin calls it in INITIALIZING until it succeeds
                    (when nobody does, after a restart of this node, it connects by itself)
    /c2_status      std_msgs/String, latched: connecting | connected | bypassed

A handshake POSTs this robot's id, graph_maps_hash and cameras to
http://C2_IP:C2_PORT/api/fleet/handshake, syncs maps/c2/ to the reply (/map_manager/sync_c2_maps),
connects to C2's MQTT broker and reports connected. From then on every /robot_main_status goes to
htxgrrt/v1/<robot_id>/status, and C2's commands (htxgrrt/v1/<robot_id>/cmd/<kind>) call this
robot's ROS services, each answered on htxgrrt/v1/<robot_id>/reply. Once connected it stays
connected: paho reconnects on its own if C2 drops, always with a clean session, so commands sent
while the robot was away are never run later.

For the mission executor (mission_executor.py), which has no link to C2 of its own:

    cmd/mission, cmd/mission_ack -> /mission_executor/command, ack
    /mission_executor/report     -> htxgrrt/v1/<robot_id>/mission, when connected
    /robot_agent/link            std_msgs/Bool, latched: connected to C2 or not
    /robot_agent/capture         StringTrigger {"folder"}: one file per camera
    /robot_agent/upload          StringTrigger {"mission_id", "key", "folder", "at", "pose"}:
                                 message = saved | refused | retry

A navplan of a mission is driven only if the executor still wants it.

Reads C2_IP, C2_PORT, C2_BYPASS, ROBOT_ID, C2_CAMERAS and ROBOT_SKILLS from the environment
(app/goaway_ws/bootup.env). With C2_BYPASS=1 the handshake answers bypassed at once and nothing
goes to C2.
"""

from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import json
import os
from pathlib import Path
import threading
import time

from htxgrrt_msgs.msg import RobotMainStatus
from htxgrrt_msgs.srv import (
    MapSyncTrigger, NavigationPlanTrigger, RelocalizeTrigger, StringTrigger)
from htxgrrt_robot_agent.c2_link import (
    C2Refused, command_topic, connection_topic, handshake_body, handshake_url, mission_topic,
    parse_cameras, parse_handshake_reply, post_json, reply_topic, status_to_json, status_topic)
from htxgrrt_robot_agent.cameras import Cameras, read_frames, save_frames
from htxgrrt_robot_agent.commands import (
    navplan_request, parse_command, parse_skills, photo_body, relocalize_request, reply_payload,
    SeenIds, upload_result)
import paho.mqtt.client as mqtt
from paho.mqtt.packettypes import PacketTypes
from paho.mqtt.properties import Properties
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rosidl_runtime_py.set_message import set_message_fields
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)

HANDSHAKE_CHECK_SEC = 1.0
TRUE_VALUES = ('1', 'true', 'yes', 'on')
SYNC_SERVICE_WAIT_SEC = 5.0
SERVICE_WAIT_SEC = 1.0
COMMAND_WORKERS = 4
# Each below C2's own reply timeout, so C2 hears the robot's answer
COMMAND_TIMEOUT_SEC = {'relocalize': 65.0, 'navplan': 20.0, 'pause': 3.0, 'cancel': 3.0,
                       'station_release': 3.0, 'mission': 9.0}
LEG_TIMEOUT_SEC = 3.0
FRAME_WAIT_SEC = 5.0
UPLOAD_TIMEOUT_SEC = 8.0
MISSION_UPLOAD_TIMEOUT_SEC = 60.0


class NotReached(Exception):
    """The robot's own service is not there or does not answer: not the same as a refusal."""


def env_flag(name, default='0'):
    return os.environ.get(name, default).strip().lower() in TRUE_VALUES


def build_mqtt_client(robot_id, on_command, on_subscribed=None, log_info=print, log_warn=print,
                      on_link=None):
    """MQTT client for this robot: online/offline on connect and will, commands to on_command."""
    conn = connection_topic(robot_id)
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f'robot_{robot_id}',
                         protocol=mqtt.MQTTv5)
    client.will_set(conn, json.dumps({'state': 'offline'}), qos=1, retain=True)
    client.reconnect_delay_set(min_delay=1, max_delay=10)

    def on_connect(c, _userdata, _flags, reason_code, _props):
        if reason_code.is_failure:
            log_warn(f'MQTT connect refused: {reason_code}')
            return
        c.subscribe(command_topic(robot_id), qos=1)
        c.publish(conn, json.dumps({'state': 'online'}), qos=1, retain=True)
        log_info('MQTT connected')
        if on_link is not None:
            on_link(True)

    def on_subscribe(_c, _userdata, _mid, _reason_codes, _props):
        if on_subscribed is not None:
            on_subscribed()

    def on_disconnect(_c, _userdata, _flags, reason_code, _props):
        log_warn(f'MQTT disconnected ({reason_code}), reconnecting')
        if on_link is not None:
            on_link(False)

    client.on_connect = on_connect
    client.on_subscribe = on_subscribe
    client.on_disconnect = on_disconnect
    client.on_message = lambda _c, _userdata, msg: on_command(msg)
    return client


class RobotAgent(Node):

    def __init__(self):
        super().__init__('robot_agent')
        self.declare_parameter('c2_ip', os.environ.get('C2_IP', '127.0.0.1'))
        self.declare_parameter('c2_port', int(os.environ.get('C2_PORT', '3010') or 3010))
        self.declare_parameter('c2_bypass', env_flag('C2_BYPASS'))
        self.declare_parameter('robot_id', os.environ.get('ROBOT_ID', ''))
        self.declare_parameter('cameras', os.environ.get('C2_CAMERAS', ''))
        self.declare_parameter('skills', os.environ.get('ROBOT_SKILLS', 'va'))
        self.declare_parameter('ui_port', 3001)
        self.declare_parameter('rosbridge_port', 9090)
        self.declare_parameter('timeout_sec', 3.0)
        self.declare_parameter('handshake_after_sec', 5.0)
        self.declare_parameter('sync_timeout_sec', 60.0)
        self.declare_parameter('relocalize_service', '/relocalize')
        self.declare_parameter('navplan_service', '/navigation_plan')
        self.declare_parameter('pause_service', '/goaway_quadruped_controller/quadruped_pause')
        self.declare_parameter('cancel_service', '/cancel_goal')
        self.declare_parameter('station_release_service', '/station_release')
        self.declare_parameter('mission_service', '/mission_executor/command')
        self.declare_parameter('ack_topic', '/mission_executor/ack')
        self.declare_parameter('report_topic', '/mission_executor/report')
        self.declare_parameter('link_topic', '/robot_agent/link')
        self.declare_parameter('capture_service', '/robot_agent/capture')
        self.declare_parameter('upload_service', '/robot_agent/upload')

        self._ip = str(self.get_parameter('c2_ip').value)
        self._port = int(self.get_parameter('c2_port').value)
        self._bypass = bool(self.get_parameter('c2_bypass').value)
        self._robot_id = str(self.get_parameter('robot_id').value)
        self._url = handshake_url(self._ip, self._port)
        try:
            cameras = parse_cameras(str(self.get_parameter('cameras').value))
        except ValueError as exc:
            self.get_logger().error(f'C2_CAMERAS ignored: {exc}')
            cameras = {}
        try:
            self._skills = ('mission', *parse_skills(str(self.get_parameter('skills').value)))
        except ValueError as exc:
            self.get_logger().error(f'ROBOT_SKILLS ignored: {exc}')
            self._skills = ('mission',)

        self._lock = threading.Lock()
        self._handshake_busy = threading.Lock()
        self._maps_hash = ''
        self._robot_info = {}
        self._status = ''
        self._last_error = None
        self._handshake_at = time.monotonic()
        self._mqtt = None
        self._mqtt_target = None
        self._seen = SeenIds()
        self._pool = ThreadPoolExecutor(max_workers=COMMAND_WORKERS)

        group = ReentrantCallbackGroup()
        self._cameras = Cameras(cameras)
        self._status_pub = self.create_publisher(String, '/c2_status', LATCHED)
        self.create_subscription(String, '/graph_maps_hash', self._on_maps_hash, LATCHED,
                                 callback_group=group)
        self.create_subscription(RobotMainStatus, '/robot_main_status', self._on_status, 10,
                                 callback_group=group)
        self._sync_cli = self.create_client(MapSyncTrigger, '/map_manager/sync_c2_maps',
                                            callback_group=group)
        svc = lambda name: str(self.get_parameter(name).value)  # noqa: E731
        self._cmd_clients = {
            'relocalize': self.create_client(RelocalizeTrigger, svc('relocalize_service'),
                                             callback_group=group),
            'navplan': self.create_client(NavigationPlanTrigger, svc('navplan_service'),
                                          callback_group=group),
            'pause': self.create_client(SetBool, svc('pause_service'), callback_group=group),
            'cancel': self.create_client(Trigger, svc('cancel_service'), callback_group=group),
            'station_release': self.create_client(Trigger, svc('station_release_service'),
                                                  callback_group=group),
            'mission': self.create_client(StringTrigger, svc('mission_service'),
                                          callback_group=group),
        }
        self._ack_pub = self.create_publisher(String, svc('ack_topic'), 10)
        self._link_pub = self.create_publisher(Bool, svc('link_topic'), LATCHED)
        self._on_link(False)
        self.create_subscription(String, svc('report_topic'), self._on_report, 10,
                                 callback_group=group)
        self.create_service(StringTrigger, svc('capture_service'), self._capture_cb,
                            callback_group=group)
        self.create_service(StringTrigger, svc('upload_service'), self._upload_cb,
                            callback_group=group)
        self.create_service(Trigger, '/c2_handshake', self._handshake_cb, callback_group=group)

        self.create_timer(HANDSHAKE_CHECK_SEC, self._handshake_check, callback_group=group)

        if self._bypass:
            self._set(RobotMainStatus.C2_BYPASSED)
            self.get_logger().warn('C2_BYPASS set: no C2 handshake')
        else:
            self._set(RobotMainStatus.C2_CONNECTING)
            self.get_logger().info(
                f'robot {self._robot_id or "(no ROBOT_ID)"}: C2 at {self._url}, '
                f'cameras: {", ".join(sorted(cameras)) or "none"}, '
                f'skills: {", ".join(self._skills)}')

    def _set(self, status):
        if status == self._status:
            return
        self._status = status
        self._status_pub.publish(String(data=status))
        self.get_logger().info(f'c2_status -> {status}')

    # -- inputs ---------------------------------------------------------------------

    def _on_maps_hash(self, msg):
        with self._lock:
            self._maps_hash = msg.data

    def _on_status(self, msg):
        with self._lock:
            info = msg.robot_info
            self._robot_info = {'type': info.type, 'make': info.make, 'model': info.model}
            client = self._mqtt
        if client is not None and client.is_connected():
            client.publish(status_topic(self._robot_id), status_to_json(msg), qos=0)

    # -- handshake ------------------------------------------------------------------

    def _handshake_cb(self, _request, response):
        if self._bypass:
            response.success, response.message = True, 'bypassed'
        else:
            response.success, response.message = self._try_handshake()
        return response

    def _handshake_check(self):
        """Navigation asks for the handshake only at boot: after a restart of this node, do it."""
        if (self._bypass or self._status == RobotMainStatus.C2_CONNECTED
                or time.monotonic() - self._handshake_at
                < float(self.get_parameter('handshake_after_sec').value)):
            return
        self._try_handshake()

    def _try_handshake(self):
        if not self._handshake_busy.acquire(blocking=False):
            return False, 'a handshake is already running'
        try:
            ok, message = self._handshake()
        finally:
            self._handshake_at = time.monotonic()
            self._handshake_busy.release()
        if not ok and message != self._last_error:
            self.get_logger().warn(f'C2 handshake: {message}')
        self._last_error = None if ok else message
        return ok, message

    def _handshake(self):
        with self._lock:
            body = handshake_body(self._robot_id, dict(self._robot_info), self._maps_hash,
                                  int(self.get_parameter('ui_port').value),
                                  int(self.get_parameter('rosbridge_port').value),
                                  cameras=self._cameras.topics, skills=self._skills)
        timeout = float(self.get_parameter('timeout_sec').value)
        try:
            reply = parse_handshake_reply(post_json(self._url, body, timeout))
        except C2Refused as exc:
            return False, f'C2 refused: {exc}'
        except OSError as exc:
            return False, f'C2 not reachable at {self._url}: {exc}'
        except ValueError as exc:
            return False, f'bad C2 reply: {exc}'

        ok, message = self._sync_maps(reply)
        if not ok:
            return False, f'map sync failed: {message}'

        self._start_mqtt(reply.mqtt_host, reply.mqtt_port)
        self._set(RobotMainStatus.C2_CONNECTED)
        return True, f'connected to C2 at {self._ip}:{self._port} ({message})'

    def _sync_maps(self, reply):
        """Replace maps/c2/ with the reply's maps (map_manager skips it when the hash matches)."""
        if not self._sync_cli.wait_for_service(timeout_sec=SYNC_SERVICE_WAIT_SEC):
            return False, '/map_manager/sync_c2_maps is not available'
        request = MapSyncTrigger.Request()
        request.base_url = reply.base_url
        request.map_ids = list(reply.map_ids)
        request.expected_hash = reply.expected_hash
        result = self._wait(self._sync_cli.call_async(request),
                            float(self.get_parameter('sync_timeout_sec').value))
        if result is None:
            return False, 'no answer from /map_manager/sync_c2_maps'
        return result.success, result.message

    @staticmethod
    def _wait(future, timeout):
        """Wait for a service future: its result, or None on timeout or failure."""
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            future.cancel()
            return None
        return future.result()

    # -- commands -------------------------------------------------------------------

    def _on_command(self, msg):
        """Parse on the paho thread, drop repeats, run the rest on the worker pool."""
        try:
            cmd = parse_command(msg.topic, msg.payload, self._robot_id)
        except ValueError as exc:
            self.get_logger().warn(f'C2 command ignored: {exc}')
            request_id = self._request_id_of(msg.payload)
            if request_id:
                self._reply(request_id, False, f'bad command: {exc}')
            return
        if self._seen.seen(cmd.request_id):
            return
        if cmd.kind == 'mission_ack':
            self._ack_pub.publish(String(data=json.dumps(cmd.args)))
            return
        self._pool.submit(self._run_command, cmd)

    @staticmethod
    def _request_id_of(payload):
        try:
            rid = json.loads(payload).get('request_id')
        except (ValueError, AttributeError, UnicodeDecodeError):
            return None
        return rid if isinstance(rid, str) and 0 < len(rid) <= 64 else None

    def _run_command(self, cmd):
        try:
            if self._status != RobotMainStatus.C2_CONNECTED:
                ok, message, extra = False, 'not connected to C2', {}
            elif cmd.kind == 'photos':
                ok, message, extra = self._take_photos(cmd.args)
            else:
                leg, extra = cmd.args.get('mission') if cmd.kind == 'navplan' else None, {}
                ok, message = True, ''
                if leg:
                    ok, message = self._call_service(
                        'mission', {**leg, 'op': 'leg', 'navplan_id': cmd.args['navplan_id']},
                        LEG_TIMEOUT_SEC)
                if ok:
                    ok, message = self._call_service(cmd.kind, cmd.args)
        except NotReached as exc:
            ok, message, extra = False, str(exc), {'reached': False}
        except Exception as exc:  # noqa: BLE001  any failure still answers C2
            ok, message, extra = False, f'{cmd.kind} failed: {exc}', {}
        # Reply first; and one call site per severity (rclpy refuses a site that changes it)
        self._reply(cmd.request_id, ok, message, **extra)
        if ok:
            self.get_logger().info(f'C2 {cmd.kind}: {message}')
        else:
            self.get_logger().warn(f'C2 {cmd.kind}: {message}')

    def _call_service(self, kind, args, timeout=None):
        client = self._cmd_clients[kind]
        if not client.wait_for_service(timeout_sec=SERVICE_WAIT_SEC):
            raise NotReached(f'{client.srv_name} is not available')
        request = client.srv_type.Request()
        if kind == 'relocalize':
            set_message_fields(request, relocalize_request(args))
        elif kind == 'navplan':
            now = datetime.now().astimezone().isoformat(timespec='seconds')
            set_message_fields(request, navplan_request(args, now))
        elif kind == 'pause':
            request.data = bool(args['paused'])
        elif kind == 'mission':
            request.data = json.dumps(args)
        result = self._wait(client.call_async(request), timeout or COMMAND_TIMEOUT_SEC[kind])
        if result is None:
            raise NotReached(f'no answer from {client.srv_name}')
        return bool(result.success), result.message or ('ok' if result.success else 'refused')

    def _take_photos(self, args):
        frames, wrong = self._cameras.take(FRAME_WAIT_SEC)
        if not frames:
            return False, wrong, {'count': 0}
        url = f'http://{self._ip}:{self._port}{args["upload_path"]}'
        try:
            post_json(url, photo_body(frames), UPLOAD_TIMEOUT_SEC)
        except (C2Refused, OSError, ValueError) as exc:
            return False, f'photo upload failed: {exc}', {'count': 0}
        note = f' ({wrong})' if wrong else ''
        return True, f'{len(frames)} photo{"s" if len(frames) != 1 else ""} saved{note}', \
            {'count': len(frames)}

    # -- for the mission executor -----------------------------------------------------

    def _on_link(self, connected):
        self._link_pub.publish(Bool(data=connected))

    def _on_report(self, msg):
        with self._lock:
            client = self._mqtt
        if client is not None and client.is_connected():
            client.publish(mission_topic(self._robot_id), msg.data, qos=1)

    def _capture_cb(self, request, response):
        try:
            folder = Path(json.loads(request.data)['folder'])
            frames, wrong = self._cameras.take(FRAME_WAIT_SEC)
            if frames:
                save_frames(frames, folder)
            response.success, response.message = bool(frames), wrong
        except (ValueError, KeyError, TypeError, OSError) as exc:
            response.success, response.message = False, f'photos not saved: {exc}'
        return response

    def _upload_cb(self, request, response):
        """Send a photo set of a mission. Files that can't be read will not get better."""
        try:
            r = json.loads(request.data)
            url = f'http://{self._ip}:{self._port}' \
                  f'/api/fleet/missions/{r["mission_id"]}/photos/{r["key"]}'
            at, pose = r['at'], r['pose']
            frames = read_frames(Path(r['folder']))
        except (ValueError, KeyError, TypeError, OSError) as exc:
            self.get_logger().error(f'mission photos dropped: {exc!r}')
            frames = []
        how = upload_result(post_json, url, frames, at, pose, time.time(),
                            MISSION_UPLOAD_TIMEOUT_SEC) if frames else 'refused'
        response.success, response.message = how == 'saved', how
        return response

    def _reply(self, request_id, success, message, **extra):
        with self._lock:
            client = self._mqtt
        if client is None or not client.is_connected():
            return
        props = Properties(PacketTypes.PUBLISH)
        props.CorrelationData = request_id.encode()
        client.publish(reply_topic(self._robot_id),
                       reply_payload(request_id, success, message, **extra),
                       qos=1, properties=props)

    # -- MQTT -----------------------------------------------------------------------

    def _start_mqtt(self, host, port):
        """Connect once; a later handshake naming another broker replaces the client."""
        with self._lock:
            if self._mqtt is not None and self._mqtt_target == (host, port):
                return
            old = self._mqtt
            self._mqtt = None
        if old is not None:
            self._stop_mqtt(old)

        log = self.get_logger()
        client = build_mqtt_client(
            self._robot_id, self._on_command,
            log_info=lambda m: log.info(f'{m} ({host}:{port})'), log_warn=log.warn,
            on_link=self._on_link)
        client.connect_async(host, port, keepalive=10, clean_start=True)
        client.loop_start()
        with self._lock:
            self._mqtt = client
            self._mqtt_target = (host, port)

    def _stop_mqtt(self, client):
        # A clean disconnect sends no will, so say offline first
        if client.is_connected():
            client.publish(connection_topic(self._robot_id), json.dumps({'state': 'offline'}),
                           qos=1, retain=True).wait_for_publish(timeout=1.0)
        client.disconnect()
        client.loop_stop()

    def shutdown(self):
        with self._lock:
            client, self._mqtt = self._mqtt, None
        if client is not None:
            self._stop_mqtt(client)
        self._pool.shutdown(wait=False, cancel_futures=True)
        self._cameras.close()


def main():
    rclpy.init()
    node = RobotAgent()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
