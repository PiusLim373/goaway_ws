"""
C2 commands over MQTT, without ROS plumbing: parsing, ROS request fields and replies.

    htxgrrt/v1/<robot_id>/cmd/<kind>   {"request_id", ...args}   (C2 -> robot)
    htxgrrt/v1/<robot_id>/reply        {"request_id", "success", "message", ...}

See htxgrrt_c2/c2_revamp.md section 4.2.
"""

import base64
from collections import OrderedDict
from dataclasses import dataclass
import json
import math
import re

from htxgrrt_robot_agent.c2_link import TOPIC_PREFIX

KINDS = ('relocalize', 'navplan', 'pause', 'cancel', 'photos', 'station_release')
REQUEST_ID_RE = re.compile(r'^[A-Za-z0-9_-]{1,64}$')
PHOTO_PATH_PREFIX = '/api/fleet/photos/'
MAP_FRAME = 'map'


@dataclass
class Command:
    kind: str
    request_id: str
    args: dict


def _number(args, key):
    v = args.get(key)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValueError(f'{key} must be a finite number')


def _check_args(kind, args):
    if kind == 'relocalize':
        if not isinstance(args.get('map_id'), str) or not args['map_id']:
            raise ValueError('map_id must be a non-empty string')
        for key in ('x', 'y', 'yaw'):
            _number(args, key)
    elif kind == 'navplan':
        nid = args.get('navplan_id')
        if isinstance(nid, bool) or not isinstance(nid, int) or nid <= 0:
            raise ValueError('navplan_id must be a positive integer')
        wps = args.get('waypoints')
        if not isinstance(wps, list) or not wps or not all(isinstance(w, dict) for w in wps):
            raise ValueError('waypoints must be a non-empty list of objects')
        if not isinstance(args.get('end_action', ''), str):
            raise ValueError('end_action must be a string')
    elif kind == 'pause':
        if not isinstance(args.get('paused'), bool):
            raise ValueError('paused must be true or false')
    elif kind == 'photos':
        path = args.get('upload_path')
        if not isinstance(path, str) or not path.startswith(PHOTO_PATH_PREFIX):
            raise ValueError(f'upload_path must start with {PHOTO_PATH_PREFIX}')


def parse_command(topic, payload, robot_id):
    """One command message as a Command; ValueError says what is wrong."""
    parts = topic.split('/')
    if len(parts) != 5 or '/'.join(parts[:2]) != TOPIC_PREFIX or parts[3] != 'cmd':
        raise ValueError(f'not a command topic: {topic}')
    if parts[2] != robot_id:
        raise ValueError(f'command for robot {parts[2]}, not {robot_id}')
    kind = parts[4]
    if kind not in KINDS:
        raise ValueError(f'unknown command kind {kind!r}')
    try:
        data = json.loads(payload)
    except (ValueError, UnicodeDecodeError) as exc:
        raise ValueError('payload is not JSON') from exc
    if not isinstance(data, dict):
        raise ValueError('payload is not a JSON object')
    request_id = data.pop('request_id', None)
    if not isinstance(request_id, str) or not REQUEST_ID_RE.match(request_id):
        raise ValueError('request_id missing or bad')
    _check_args(kind, data)
    return Command(kind, request_id, data)


def yaw_to_quaternion(yaw):
    return {'x': 0.0, 'y': 0.0, 'z': math.sin(yaw / 2), 'w': math.cos(yaw / 2)}


def relocalize_request(args):
    """Build the RelocalizeTrigger request (zero covariance: localization_manager uses its own)."""
    return {
        'map_id': args['map_id'],
        'initial_pose': {
            'header': {'frame_id': MAP_FRAME},
            'pose': {
                'pose': {
                    'position': {'x': float(args['x']), 'y': float(args['y']), 'z': 0.0},
                    'orientation': yaw_to_quaternion(float(args['yaw'])),
                },
                'covariance': [0.0] * 36,
            },
        },
    }


def navplan_request(args, now_iso):
    """Build the NavigationPlanTrigger request."""
    return {'navigation_plan': {'navplan_id': args['navplan_id'], 'timestamp': now_iso,
                                'status': 'created', 'waypoints': args['waypoints'],
                                'end_action': args.get('end_action', '')}}


def reply_payload(request_id, success, message, **extra):
    return json.dumps({'request_id': request_id, 'success': bool(success),
                       'message': str(message), **extra}).encode()


class SeenIds:
    """Request ids already handled, so a redelivered command runs once."""

    def __init__(self, maxlen=64):
        self._ids = OrderedDict()
        self._maxlen = maxlen

    def seen(self, request_id):
        if request_id in self._ids:
            return True
        self._ids[request_id] = None
        while len(self._ids) > self._maxlen:
            self._ids.popitem(last=False)
        return False


def frame_file_ext(fmt):
    return 'png' if 'png' in (fmt or '') else 'jpg'


def photo_body(frames):
    """Build the JSON upload body for (camera key, format, bytes) frames."""
    return {'frames': [{'camera': key, 'format': fmt, 'data': base64.b64encode(data).decode()}
                       for key, fmt, data in frames]}
