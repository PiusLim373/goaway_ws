import base64
import json
import math

from htxgrrt_robot_agent.c2_link import C2Refused
from htxgrrt_robot_agent.commands import (
    frame_file_ext, KINDS, navplan_request, parse_command, parse_skills, photo_body,
    relocalize_request, reply_payload, SeenIds, upload_result)
import pytest

ROBOT = 'go2_01'


def topic(kind, robot=ROBOT):
    return f'htxgrrt/v1/{robot}/cmd/{kind}'


def payload(**args):
    return json.dumps({'request_id': 'abc123', **args}).encode()


WAYPOINT = {'id': 1, 'name': 'POI1', 'map_id': 'm1', 'type': 'poi',
            'pose': {'position': {'x': 1.0, 'y': 2.0, 'z': 0.0},
                     'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}}}

VALID = {
    'relocalize': {'map_id': 'm1', 'x': 1.0, 'y': -2, 'yaw': 0.5},
    'navplan': {'navplan_id': 1796731883011, 'waypoints': [WAYPOINT], 'end_action': 'station'},
    'pause': {'paused': True},
    'cancel': {},
    'photos': {'upload_path': '/api/fleet/photos/tok_1'},
    'station_release': {},
    'mission': {'op': 'have', 'mission_id': 'm_1'},
    'mission_ack': {'mission_id': 'm_1', 'seq': 4},
}


def test_kinds():
    assert KINDS == ('relocalize', 'navplan', 'pause', 'cancel', 'photos', 'station_release',
                     'mission', 'mission_ack')


@pytest.mark.parametrize('kind', KINDS)
def test_parse_command_kinds(kind):
    cmd = parse_command(topic(kind), payload(**VALID[kind]), ROBOT)
    assert (cmd.kind, cmd.request_id, cmd.args) == (kind, 'abc123', VALID[kind])


@pytest.mark.parametrize('t, body, match', [
    (topic('pause', 'other'), payload(paused=True), 'robot'),
    (topic('jump'), payload(), 'kind'),
    (topic('pause'), b'not json', 'JSON'),
    (topic('pause'), b'[1]', 'object'),
    (topic('pause'), json.dumps({'paused': True}).encode(), 'request_id'),
    (topic('pause'), payload(paused='yes'), 'paused'),
    (topic('pause'), payload(), 'paused'),
    (topic('navplan'), payload(navplan_id='1', waypoints=[WAYPOINT]), 'navplan_id'),
    (topic('navplan'), payload(navplan_id=True, waypoints=[WAYPOINT]), 'navplan_id'),
    (topic('navplan'), payload(navplan_id=5, waypoints=[]), 'waypoints'),
    (topic('navplan'), payload(navplan_id=5, waypoints=[WAYPOINT], end_action=3), 'end_action'),
    (topic('relocalize'), payload(map_id='', x=0, y=0, yaw=0), 'map_id'),
    (topic('relocalize'), payload(map_id='m', x='1', y=0, yaw=0), 'x'),
    (topic('relocalize'), payload(map_id='m', x=float('nan'), y=0, yaw=0), 'x'),
    (topic('photos'), payload(upload_path='http://evil/x'), 'upload_path'),
    ('htxgrrt/v1/go2_01/status', payload(), 'topic'),
])
def test_parse_command_rejects(t, body, match):
    with pytest.raises(ValueError, match=match):
        parse_command(t, body, ROBOT)


def test_relocalize_request_quaternion():
    req = relocalize_request({'map_id': 'm1', 'x': 1.0, 'y': 2.0, 'yaw': math.pi / 2})
    assert req['map_id'] == 'm1'
    pose = req['initial_pose']
    assert pose['header']['frame_id'] == 'map'
    q = pose['pose']['pose']['orientation']
    assert q['z'] == pytest.approx(math.sin(math.pi / 4))
    assert q['w'] == pytest.approx(math.cos(math.pi / 4))
    assert pose['pose']['pose']['position'] == {'x': 1.0, 'y': 2.0, 'z': 0.0}
    assert pose['pose']['covariance'] == [0.0] * 36


def test_navplan_request():
    req = navplan_request(VALID['navplan'], '2026-12-09T10:00:00+08:00')
    plan = req['navigation_plan']
    assert plan['navplan_id'] == 1796731883011
    assert plan['status'] == 'created'
    assert plan['timestamp'] == '2026-12-09T10:00:00+08:00'
    assert plan['waypoints'] == [WAYPOINT]
    assert plan['end_action'] == 'station'


def test_navplan_request_without_end_action_leaves_it_empty():
    # navplan_processor refuses an empty end_action with a reason C2 can show
    args = {'navplan_id': 5, 'waypoints': [WAYPOINT]}
    assert navplan_request(args, 'now')['navigation_plan']['end_action'] == ''


def test_reply_payload():
    assert json.loads(reply_payload('r1', True, 'ok', count=2)) == {
        'request_id': 'r1', 'success': True, 'message': 'ok', 'count': 2}


def test_seen_ids_drops_repeats_and_forgets_oldest():
    seen = SeenIds(maxlen=64)
    assert not seen.seen('id0')
    assert seen.seen('id0')
    for k in range(1, 65):
        assert not seen.seen(f'id{k}')
    assert not seen.seen('id0')


def test_frame_file_ext():
    assert frame_file_ext('jpeg') == 'jpg'
    assert frame_file_ext('rgb8; png compressed bgr8') == 'png'
    assert frame_file_ext('') == 'jpg'


def test_photo_body():
    body = photo_body([('front', 'jpeg', b'\xff\xd8abc')])
    assert body == {'frames': [{'camera': 'front', 'format': 'jpeg',
                                'data': base64.b64encode(b'\xff\xd8abc').decode()}]}


LEG = {'mission_id': 'm_1', 'visit': 2, 'last': True}


def test_navplan_of_a_mission():
    cmd = parse_command(topic('navplan'), payload(**VALID['navplan'], mission=LEG), ROBOT)
    assert cmd.args['mission'] == LEG
    assert 'mission' not in navplan_request(cmd.args, 'now')['navigation_plan']


@pytest.mark.parametrize('kind, bad', [
    ('navplan', {'mission': 'm_1'}),
    ('navplan', {'mission': {**LEG, 'visit': '2'}}),
    ('navplan', {'mission': {**LEG, 'visit': True}}),
    ('navplan', {'mission': {**LEG, 'last': 1}}),
    ('mission', {'op': 'dance'}),
    ('mission', {'op': 'leg'}),
    ('mission', {'mission_id': ''}),
    ('mission_ack', {'seq': 'x'}),
    ('mission_ack', {'mission_id': None}),
])
def test_bad_mission_commands(kind, bad):
    with pytest.raises(ValueError):
        parse_command(topic(kind), payload(**{**VALID[kind], **bad}), ROBOT)


def test_parse_skills():
    assert parse_skills(' va, sound,,va') == ('sound', 'va')
    assert parse_skills('') == ()
    with pytest.raises(ValueError, match='juggle'):
        parse_skills('va,juggle')


@pytest.mark.parametrize('error, result', [
    (None, 'saved'),
    (C2Refused('gone', 404), 'refused'), (C2Refused('bad photo', 400), 'refused'),
    (C2Refused('wrong address', 403), 'retry'), (C2Refused('later', 429), 'retry'),
    (OSError('no route'), 'retry'), (ValueError('not JSON'), 'retry'),
])
def test_upload_result(error, result):
    sent = []

    def post(url, body, timeout):
        sent.append((url, body, timeout))
        if error is not None:
            raise error
        return {}
    pose = {'map': 'm', 'x': 1.0, 'y': 2.0}
    assert upload_result(post, 'u', [('front', 'jpeg', b'x')], 5.0, pose, 9.0, 60.0) == result
    url, body, timeout = sent[0]
    assert (url, timeout, body['at'], body['pose'], body['sent_at']) == ('u', 60.0, 5.0, pose, 9.0)
    assert body['frames'][0]['camera'] == 'front'
