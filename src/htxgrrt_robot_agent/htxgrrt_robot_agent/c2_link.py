"""
The C2 contract, without ROS plumbing: handshake request / reply and MQTT topics.

See htxgrrt_c2/c2_revamp.md section 4.
"""

from dataclasses import dataclass
import json
import re
import urllib.error
import urllib.request

from rosidl_runtime_py.convert import message_to_ordereddict

TOPIC_PREFIX = 'htxgrrt/v1'
CAMERA_KEY_RE = re.compile(r'^[A-Za-z0-9_]+$')


def handshake_url(ip, port):
    return f'http://{ip}:{port}/api/fleet/handshake'


def handshake_body(robot_id, robot_info, graph_maps_hash, ui_port, rosbridge_port, cameras=(),
                   skills=()):
    return {'robot_id': robot_id, 'robot_info': robot_info, 'graph_maps_hash': graph_maps_hash,
            'ui_port': ui_port, 'rosbridge_port': rosbridge_port, 'cameras': sorted(cameras),
            'skills': sorted(skills)}


def parse_cameras(text):
    """C2_CAMERAS 'key=topic[,key=topic]' as {key: topic}; ValueError names a bad entry."""
    cameras = {}
    for entry in (e.strip() for e in (text or '').split(',')):
        if not entry:
            continue
        key, sep, topic = (s.strip() for s in entry.partition('='))
        if not sep or not CAMERA_KEY_RE.match(key) or not topic.startswith('/'):
            raise ValueError(f'bad camera {entry!r}: want key=/topic')
        if key in cameras:
            raise ValueError(f'camera {key!r} listed twice')
        cameras[key] = topic
    return cameras


@dataclass
class HandshakeReply:
    map_ids: list
    expected_hash: str
    base_url: str
    mqtt_host: str
    mqtt_port: int


def parse_handshake_reply(data):
    """Parse C2's JSON reply into a HandshakeReply; ValueError names the bad field."""
    if not isinstance(data, dict):
        raise ValueError('reply is not a JSON object')
    map_ids = data.get('map_ids')
    if not isinstance(map_ids, list) or not all(isinstance(m, str) for m in map_ids):
        raise ValueError('map_ids must be a list of strings')
    expected_hash = data.get('expected_hash')
    if not isinstance(expected_hash, str):
        raise ValueError('expected_hash must be a string')
    base_url = data.get('base_url')
    if not isinstance(base_url, str) or not base_url:
        raise ValueError('base_url missing')
    mqtt = data.get('mqtt')
    if (not isinstance(mqtt, dict) or not isinstance(mqtt.get('host'), str) or not mqtt['host']
            or not isinstance(mqtt.get('port'), int)):
        raise ValueError('mqtt must be {host, port}')
    return HandshakeReply(map_ids, expected_hash, base_url, mqtt['host'], mqtt['port'])


class C2Refused(Exception):
    """C2 answered 4xx (e.g. robot not registered); str() is C2's reason, code the status."""

    def __init__(self, reason, code=400):
        super().__init__(reason)
        self.code = code


def post_json(url, body, timeout):
    """
    POST body as JSON and return the JSON reply.

    Raises C2Refused (4xx, with C2's detail), OSError (network, 5xx) or ValueError (bad JSON).
    """
    req = urllib.request.Request(url, data=json.dumps(body).encode(), method='POST',
                                 headers={'Content-Type': 'application/json'})
    try:
        # C2 address from bootup.env
        with urllib.request.urlopen(req, timeout=timeout) as resp:  # noqa: S310
            return json.loads(resp.read())
    except urllib.error.HTTPError as exc:
        if not 400 <= exc.code < 500:
            raise
        try:
            detail = json.loads(exc.read()).get('detail')
        except (ValueError, AttributeError):
            detail = None
        reason = detail if isinstance(detail, str) and detail else f'HTTP {exc.code}'
        raise C2Refused(reason, exc.code) from exc


def status_topic(robot_id):
    return f'{TOPIC_PREFIX}/{robot_id}/status'


def connection_topic(robot_id):
    return f'{TOPIC_PREFIX}/{robot_id}/connection'


def command_topic(robot_id):
    return f'{TOPIC_PREFIX}/{robot_id}/cmd/+'


def reply_topic(robot_id):
    return f'{TOPIC_PREFIX}/{robot_id}/reply'


def mission_topic(robot_id):
    return f'{TOPIC_PREFIX}/{robot_id}/mission'


def status_to_json(msg):
    """Serialise a RobotMainStatus to JSON, same field names as the msg."""
    return json.dumps(message_to_ordereddict(msg))
