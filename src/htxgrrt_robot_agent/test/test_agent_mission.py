"""What robot_agent passes between C2 and the mission executor."""

import base64
import json
import threading

from htxgrrt_msgs.msg import RobotMainStatus
from htxgrrt_msgs.srv import NavigationPlanTrigger, StringTrigger
from htxgrrt_robot_agent import robot_agent
from htxgrrt_robot_agent.c2_link import C2Refused
from htxgrrt_robot_agent.commands import Command
from htxgrrt_robot_agent.robot_agent import LATCHED, RobotAgent
import pytest
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from ros_util import spinning, until
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, String

NS = '/test_agent_mission'
ARGS = [x for k, v in {
    'c2_bypass': 'false', 'robot_id': 'test_bot', 'c2_ip': '127.0.0.1', 'skills': 'va',
    'handshake_after_sec': '1000.0',
    'cameras': f'"front={NS}/front,rear={NS}/rear"', 'navplan_service': f'{NS}/navplan',
    'mission_service': f'{NS}/command', 'report_topic': f'{NS}/report', 'ack_topic': f'{NS}/ack',
    'link_topic': f'{NS}/link', 'capture_service': f'{NS}/capture',
    'upload_service': f'{NS}/upload'}.items() for x in ('-p', f'{k}:={v}')]
LEG = {'mission_id': 'm_1', 'visit': 2, 'last': True}


class Mqtt:
    """Stands in for the paho client."""

    def __init__(self):
        self.up = True
        self.sent = []

    def is_connected(self):
        return self.up

    def publish(self, topic, payload, qos=0, retain=False, properties=None):
        self.sent.append((topic, payload, qos))
        return self

    def wait_for_publish(self, timeout=None):
        pass

    disconnect = loop_stop = lambda self: None

    def on(self, leaf):
        return [json.loads(p) for t, p, _ in self.sent if t == f'htxgrrt/v1/test_bot/{leaf}']


class Around(Node):
    """The mission executor, navigation and a camera."""

    def __init__(self):
        super().__init__('test_agent_mission_around')
        g = ReentrantCallbackGroup()
        self.wants, self.asked, self.plans, self.acks, self.links = True, [], [], [], []
        self.create_service(StringTrigger, f'{NS}/command', self._command, callback_group=g)
        self.create_service(NavigationPlanTrigger, f'{NS}/navplan', self._navplan,
                            callback_group=g)
        self.report = self.create_publisher(String, f'{NS}/report', 10)
        self.front = self.create_publisher(CompressedImage, f'{NS}/front', 10)
        self.create_timer(0.1, lambda: self.front.publish(
            CompressedImage(format='jpeg', data=b'front jpeg')), callback_group=g)
        self.create_subscription(String, f'{NS}/ack',
                                 lambda m: self.acks.append(json.loads(m.data)), 10)
        self.create_subscription(Bool, f'{NS}/link', lambda m: self.links.append(m.data), LATCHED)
        self.capture = self.create_client(StringTrigger, f'{NS}/capture', callback_group=g)
        self.upload = self.create_client(StringTrigger, f'{NS}/upload', callback_group=g)

    def _command(self, req, res):
        self.asked.append(json.loads(req.data))
        res.success, res.message = self.wants, 'ok' if self.wants else 'no longer wanted'
        return res

    def _navplan(self, req, res):
        self.plans.append(req.navigation_plan.navplan_id)
        res.success, res.message = True, 'accepted'
        return res

    def ask(self, client, **body):
        assert client.wait_for_service(10)
        done = threading.Event()
        f = client.call_async(StringTrigger.Request(data=json.dumps(body)))
        f.add_done_callback(lambda _f: done.set())
        assert done.wait(20)
        return f.result().success, f.result().message


@pytest.fixture
def rig(monkeypatch):
    monkeypatch.setattr(robot_agent, 'FRAME_WAIT_SEC', 1.5)
    with spinning(RobotAgent, Around, args=ARGS) as (agent, around):
        agent._status = RobotMainStatus.C2_CONNECTED
        agent._mqtt = Mqtt()
        assert until(lambda: agent.count_publishers(f'{NS}/report') == 1
                     and around.count_publishers(f'{NS}/ack') == 1)
        yield agent, around


def run(agent, kind, **args):
    agent._run_command(Command(kind=kind, request_id='r1', args=args))
    return agent._mqtt.on('reply')[-1]


def message(kind, **args):
    msg = type('Msg', (), {})()
    msg.topic = f'htxgrrt/v1/test_bot/cmd/{kind}'
    msg.payload = json.dumps({'request_id': 'q1', **args}).encode()
    return msg


def test_mission_command_goes_to_the_executor(rig):
    agent, around = rig
    out = run(agent, 'mission', op='start', mission_id='m_1', label='Patrol #1', blocks=[])
    assert out['success'] and around.asked == [
        {'op': 'start', 'mission_id': 'm_1', 'label': 'Patrol #1', 'blocks': []}]


def test_c2_is_told_when_the_executor_was_not_reached(rig):
    """A refusal would end the mission on C2; an executor still starting must not."""
    agent, around = rig
    assert 'reached' not in run(agent, 'mission', op='have', mission_id='m_1')
    around.wants = False
    assert 'reached' not in run(agent, 'mission', op='have', mission_id='m_1')
    agent._cmd_clients['mission'] = agent.create_client(StringTrigger, f'{NS}/nobody')
    out = run(agent, 'mission', op='have', mission_id='m_1')
    assert not out['success'] and out['reached'] is False and 'not available' in out['message']


def test_a_route_is_driven_only_if_the_mission_wants_it(rig):
    agent, around = rig
    around.wants = False
    out = run(agent, 'navplan', navplan_id=7, waypoints=[], mission=LEG)
    assert not out['success'] and 'no longer wanted' in out['message'] and around.plans == []
    assert around.asked == [{'op': 'leg', 'navplan_id': 7, **LEG}]
    around.wants = True
    assert run(agent, 'navplan', navplan_id=8, waypoints=[], mission=LEG)['success']
    assert around.plans == [8]
    assert run(agent, 'navplan', navplan_id=9, waypoints=[])['success']   # not of a mission
    assert len(around.asked) == 2 and around.plans == [8, 9]


def test_reports_go_out_only_when_connected(rig):
    agent, around = rig
    agent._mqtt.up = False
    around.report.publish(String(data='{"seq": 1}'))
    assert not until(lambda: agent._mqtt.sent, 0.7)
    agent._mqtt.up = True
    around.report.publish(String(data='{"seq": 2}'))
    assert until(lambda: agent._mqtt.on('mission') == [{'seq': 2}])
    assert agent._mqtt.sent[0][2] == 1


def test_ack_reaches_the_executor_without_a_reply(rig):
    agent, around = rig
    agent._on_command(message('mission_ack', mission_id='m_1', seq=4))
    assert until(lambda: around.acks == [{'mission_id': 'm_1', 'seq': 4}])
    assert agent._mqtt.on('reply') == []


def test_link_is_told(rig):
    agent, around = rig
    assert until(lambda: around.links == [False])
    for up in (True, False):
        agent._on_link(up)
        assert until(lambda: around.links[-1] is up)


def test_capture_writes_a_file_per_camera_that_answers(rig, tmp_path):
    _agent, around = rig
    ok, text = around.ask(around.capture, folder=str(tmp_path / 'shot_1'))
    assert ok and 'rear' in text
    assert [p.name for p in (tmp_path / 'shot_1').iterdir()] == ['front.jpg']
    assert (tmp_path / 'shot_1' / 'front.jpg').read_bytes() == b'front jpeg'


def test_pictures_taken_at_the_same_time_do_not_stop_the_node(rig):
    agent, around = rig
    agent._cameras.topics = {'front': f'{NS}/front'}
    got = []
    takers = [threading.Thread(target=lambda: got.extend(
        agent._cameras.take(5.0)[1] for _ in range(12))) for _ in range(3)]
    for t in takers:
        t.start()
    for t in takers:
        t.join()
    assert got == [''] * 36
    agent._on_link(True)
    assert until(lambda: around.links[-1] is True, 5)


def test_connects_by_itself_when_nobody_asks(monkeypatch):
    """As after a restart of this node alone: navigation asks for the handshake only at boot."""
    posts, started = [], []

    def post(url, body, timeout):
        posts.append(body['robot_id'])
        if len(posts) == 1:
            raise OSError('no network')
        return {'map_ids': [], 'expected_hash': '', 'base_url': 'http://x/api/c2maps',
                'mqtt': {'host': 'x', 'port': 1883}}
    monkeypatch.setattr(robot_agent, 'post_json', post)
    monkeypatch.setattr(RobotAgent, '_sync_maps', lambda self, reply: (True, 'maps ok'))
    monkeypatch.setattr(RobotAgent, '_start_mqtt', lambda self, *a: started.append(a))
    args = [a.replace('=1000.0', '=0.3') for a in ARGS]
    with spinning(RobotAgent, args=args) as (agent,):
        assert until(lambda: started)
        assert until(lambda: agent._status == RobotMainStatus.C2_CONNECTED)
        n = len(posts)
        assert not until(lambda: len(posts) > n, 1.5)
    assert started == [('x', 1883)]


def test_upload_sends_the_folder(rig, tmp_path, monkeypatch):
    _agent, around = rig
    (tmp_path / 'front.jpg').write_bytes(b'one')
    (tmp_path / 'rear.png').write_bytes(b'two')
    sent, answer = [], [None]

    def post(url, body, timeout):
        sent.append((url, body))
        if answer[0]:
            raise answer[0]
    monkeypatch.setattr(robot_agent, 'post_json', post)
    body = {'mission_id': 'm_1', 'key': 'shot_1', 'folder': str(tmp_path), 'at': 5.0,
            'pose': None}
    assert around.ask(around.upload, **body) == (True, 'saved')
    url, data = sent[0]
    assert url == 'http://127.0.0.1:3010/api/fleet/missions/m_1/photos/shot_1'
    assert [(f['camera'], f['format'], base64.b64decode(f['data'])) for f in data['frames']] == [
        ('front', 'jpeg', b'one'), ('rear', 'png', b'two')]
    assert data['at'] == 5.0
    answer[0] = C2Refused('unknown mission', 404)
    assert around.ask(around.upload, **body) == (False, 'refused')
    answer[0] = OSError('no route')
    assert around.ask(around.upload, **body) == (False, 'retry')
    assert around.ask(around.upload, **{**body, 'folder': str(tmp_path / 'gone')}) == \
        (False, 'refused')
    assert around.ask(around.upload, mission_id='m_1') == (False, 'refused')


def test_handshake_names_the_skills(rig, monkeypatch):
    agent, _around = rig
    seen = []

    def post(_url, body, _timeout):
        seen.append(body)
        raise OSError('stop here')
    monkeypatch.setattr(robot_agent, 'post_json', post)
    agent._handshake()
    assert seen[0]['skills'] == ['mission', 'va']
