import json

from htxgrrt_msgs.msg import RobotMainStatus
from htxgrrt_robot_agent.c2_link import (
    command_topic, connection_topic, handshake_body, handshake_url, parse_cameras,
    parse_handshake_reply, reply_topic, status_to_json, status_topic)
import pytest

REPLY = {'map_ids': [], 'expected_hash': '', 'base_url': 'http://h:3010/api/c2maps',
         'mqtt': {'host': 'h', 'port': 1883}}


def test_url():
    assert handshake_url('10.0.0.2', 3010) == 'http://10.0.0.2:3010/api/fleet/handshake'


def test_body():
    info = {'type': 'quadruped', 'make': 'unitree_robotics', 'model': 'go2'}
    assert handshake_body('go2_01', info, 'abc', 3001, 9090) == {
        'robot_id': 'go2_01', 'robot_info': info, 'graph_maps_hash': 'abc',
        'ui_port': 3001, 'rosbridge_port': 9090, 'cameras': [], 'skills': []}


def test_handshake_body_lists_cameras():
    body = handshake_body('go2_01', {}, '', 3001, 9090, cameras=('wrist', 'front'))
    assert body['cameras'] == ['front', 'wrist']


def test_handshake_body_lists_skills():
    body = handshake_body('go2_01', {}, '', 3001, 9090, skills=('va', 'mission'))
    assert body['skills'] == ['mission', 'va']


def test_parse_reply():
    r = parse_handshake_reply(REPLY)
    assert (r.mqtt_host, r.mqtt_port, r.map_ids, r.expected_hash) == ('h', 1883, [], '')
    assert r.base_url == 'http://h:3010/api/c2maps'


def test_parse_reply_missing_mqtt():
    with pytest.raises(ValueError, match='mqtt'):
        parse_handshake_reply({k: v for k, v in REPLY.items() if k != 'mqtt'})


def test_parse_reply_bad_map_ids():
    with pytest.raises(ValueError, match='map_ids'):
        parse_handshake_reply({**REPLY, 'map_ids': 'x'})


def test_parse_reply_not_object():
    with pytest.raises(ValueError):
        parse_handshake_reply([])


def test_topics():
    assert status_topic('go2_01') == 'htxgrrt/v1/go2_01/status'
    assert connection_topic('go2_01') == 'htxgrrt/v1/go2_01/connection'
    assert command_topic('go2_01') == 'htxgrrt/v1/go2_01/cmd/+'
    assert reply_topic('go2_01') == 'htxgrrt/v1/go2_01/reply'


def test_parse_cameras():
    assert parse_cameras('') == {}
    assert parse_cameras('  ') == {}
    assert parse_cameras('a=/x/compressed, b=/y/compressed') == {
        'a': '/x/compressed', 'b': '/y/compressed'}


@pytest.mark.parametrize('text', ['bad key=/x', 'a', 'a=x', 'a=/x,a=/y', '=/x'])
def test_parse_cameras_rejects(text):
    with pytest.raises(ValueError):
        parse_cameras(text)


def test_status_json():
    m = RobotMainStatus()
    m.robot_info.robot_id = 'go2_01'
    m.navigation_state = 'unlocalized'
    d = json.loads(status_to_json(m))
    assert d['robot_info']['robot_id'] == 'go2_01'
    assert d['navigation_state'] == 'unlocalized'
    assert 'pose' in d and 'graph_maps_hash' in d


def serve_once(code, body):
    """Serve one POST with (code, body) on a free local port; return its URL."""
    import http.server
    import threading

    class Handler(http.server.BaseHTTPRequestHandler):
        def do_POST(self):  # noqa: N802
            self.rfile.read(int(self.headers.get('Content-Length', 0)))
            data = json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *_args):
            pass

    server = http.server.HTTPServer(('127.0.0.1', 0), Handler)
    threading.Thread(target=server.handle_request, daemon=True).start()
    return f'http://127.0.0.1:{server.server_address[1]}/api/fleet/handshake'


def test_post_json_raises_c2_refused_with_detail():
    from htxgrrt_robot_agent.c2_link import C2Refused, post_json
    url = serve_once(403, {'detail': 'not registered in C2'})
    with pytest.raises(C2Refused, match='^not registered in C2$') as exc:
        post_json(url, {}, timeout=2.0)
    assert exc.value.code == 403


def test_post_json_server_error_stays_oserror():
    from htxgrrt_robot_agent.c2_link import post_json
    url = serve_once(500, {'detail': 'boom'})
    with pytest.raises(OSError):
        post_json(url, {}, timeout=2.0)
