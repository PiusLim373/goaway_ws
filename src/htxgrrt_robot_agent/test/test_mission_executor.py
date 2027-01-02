"""The executor node against a stand-in robot: no C2, no navigation."""

import json
from pathlib import Path
import threading

from htxgrrt_msgs.msg import RobotMainStatus
from htxgrrt_msgs.srv import StringTrigger
from htxgrrt_robot_agent.mission_executor import LATCHED, MissionExecutorNode
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from ros_util import spinning, until
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

NS = '/test_mission_executor'
NAMES = {'command_service': 'command', 'ack_topic': 'ack', 'report_topic': 'report',
         'active_topic': 'active',
         'link_topic': 'link', 'capture_service': 'capture', 'upload_service': 'upload',
         'status_topic': 'status', 'cancel_service': 'cancel', 'pause_service': 'pause',
         'va_set_service': 'va_set', 'va_anomaly_topic': 'va_anomaly',
         'va_status_topic': 'va_status'}


class FakeRobot(Node):
    """Everything around the executor node."""

    def __init__(self, answers=True):
        super().__init__('test_mission_executor_robot')
        g = ReentrantCallbackGroup()
        self.calls, self.reports, self.active = [], [], []
        self.nav = {'id': 0, 'status': '', 'paused': False}
        self.mute = threading.Event()
        self.link = self.create_publisher(Bool, f'{NS}/link', LATCHED)
        self.va_status = self.create_publisher(String, f'{NS}/va_status', LATCHED)
        self.anomaly = self.create_publisher(String, f'{NS}/va_anomaly', 10)
        self.ack = self.create_publisher(String, f'{NS}/ack', 10)
        self.status = self.create_publisher(RobotMainStatus, f'{NS}/status', 10)
        self.create_subscription(String, f'{NS}/report',
                                 lambda m: self.reports.append(json.loads(m.data)), 10,
                                 callback_group=g)
        self.create_subscription(Bool, f'{NS}/active',
                                 lambda m: self.active.append(m.data), LATCHED,
                                 callback_group=g)
        self.command = self.create_client(StringTrigger, f'{NS}/command', callback_group=g)
        self.create_timer(0.1, self._status, callback_group=g)
        if answers:
            self.create_service(StringTrigger, f'{NS}/capture', self._capture, callback_group=g)
            self.create_service(StringTrigger, f'{NS}/upload', self._upload, callback_group=g)
            self.create_service(StringTrigger, f'{NS}/va_set', self._va, callback_group=g)
            self.create_service(Trigger, f'{NS}/cancel', self._cancel, callback_group=g)
            self.create_service(SetBool, f'{NS}/pause', self._pause, callback_group=g)

    def _status(self):
        msg = RobotMainStatus()
        msg.current_map_id = 'map1'
        msg.pose.position.x, msg.pose.position.y = 1.0, 2.0
        msg.current_navplan_id = self.nav['id']
        msg.current_navplan_status = self.nav['status']
        msg.is_paused = self.nav['paused']
        self.status.publish(msg)

    def _capture(self, req, res):
        folder = Path(json.loads(req.data)['folder'])
        self.calls.append('capture')
        folder.mkdir(parents=True, exist_ok=True)
        (folder / 'front.jpg').write_bytes(b'jpeg')
        res.success, res.message = True, '1 photo'
        return res

    def _upload(self, req, res):
        self.calls.append(('upload', json.loads(req.data)))
        res.success, res.message = True, 'saved'
        return res

    def _va(self, req, res):
        self.calls.append(('va', json.loads(req.data)))
        self.va_status.publish(String(data=req.data))
        res.success = True
        return res

    def _cancel(self, _req, res):
        self.calls.append('cancel')
        self.nav['status'] = 'cancelled'
        res.success = True
        return res

    def _pause(self, req, res):
        self.calls.append(('pause', req.data))
        self.nav['paused'] = req.data
        res.success = True
        return res

    def ask(self, op, **args):
        body = {'op': op, 'mission_id': 'm_1', **args}
        done = threading.Event()
        f = self.command.call_async(StringTrigger.Request(data=json.dumps(body)))
        f.add_done_callback(lambda _f: done.set())
        assert done.wait(12), f'{op} not answered'
        return f.result().success, f.result().message

    @property
    def last(self):
        return self.reports[-1] if self.reports else {'state': None}


def block(i, btype, lane=None, **p):
    out = {'id': i, 'type': btype, 'p': p}
    return out if lane is None else {**out, 'blocks': lane}


PHOTO = block('p', 'photos', on_fail='fail')
WAIT = block('w', 'wait', sec=1)
GOTO = block('g', 'goto', pin='P1', pin_name='P1', mode='through', on_fail='fail')
WATCH = block('v', 'va', [], on=True, detect=['fire'], next='intervene')


def params(tmp_path, **more):
    out = []
    for k, v in {**{k: f'{NS}/{v}' for k, v in NAMES.items()}, 'missions_dir': tmp_path,
                 'skills': 'va', **more}.items():
        out += ['-p', f'{k}:={v}']
    return out


def start(node, robot, *blocks):
    assert robot.command.wait_for_service(10)
    assert until(lambda: node.pose() is not None)
    assert until(lambda: robot.count_publishers(f'{NS}/report') == 1)
    robot.link.publish(Bool(data=True))
    ok, message = robot.ask('start', label='Patrol #1', blocks=list(blocks))
    assert ok, message


def test_local_mission_and_its_photos(tmp_path):
    with spinning(MissionExecutorNode, FakeRobot, args=params(tmp_path)) as (node, robot):
        start(node, robot, PHOTO, WAIT)
        assert until(lambda: robot.last['state'] == 'completed'), robot.last
        assert robot.last['shots'][0]['count'] == 1
        assert list(tmp_path.glob('m_1/shot_1/front.jpg'))
        robot.ack.publish(String(data=json.dumps({'mission_id': 'm_1',
                                                  'seq': robot.last['seq']})))
        up = lambda: [c[1] for c in robot.calls if c[0] == 'upload']  # noqa: E731
        assert until(up)
        assert up()[0]['key'] == 'shot_1'
        assert up()[0]['pose'] == {'map': 'map1', 'x': 1.0, 'y': 2.0}
        assert until(lambda: not (tmp_path / 'm_1').exists())


def test_a_late_listener_gets_the_last_report(tmp_path):
    with spinning(MissionExecutorNode, FakeRobot, args=params(tmp_path)) as (node, robot):
        start(node, robot, WAIT)
        assert until(lambda: robot.last['state'] == 'completed'), robot.last
        late = []
        robot.create_subscription(String, f'{NS}/report',
                                  lambda m: late.append(json.loads(m.data)), LATCHED)
        assert until(lambda: late)
        assert late[-1]['state'] == 'completed'


def test_goto_ends_when_the_robot_arrives(tmp_path):
    with spinning(MissionExecutorNode, FakeRobot, args=params(tmp_path)) as (node, robot):
        start(node, robot, GOTO)
        assert until(lambda: robot.last.get('want')), robot.last
        visit = robot.last['want']['visit']
        assert not robot.ask('leg', navplan_id=7, visit=visit + 1, last=True)[0]
        assert robot.ask('leg', navplan_id=7, visit=visit, last=True)[0]
        robot.nav.update(id=7, status='executing')
        assert not until(lambda: robot.last['state'] == 'completed', 1.0)
        robot.nav['status'] = 'completed'
        assert until(lambda: robot.last['state'] == 'completed'), robot.last


def test_anomaly_stops_the_robot(tmp_path):
    with spinning(MissionExecutorNode, FakeRobot, args=params(tmp_path)) as (node, robot):
        start(node, robot, WATCH, GOTO)
        assert until(lambda: robot.last.get('want')), robot.last
        assert ('va', {'on': True, 'detect': ['fire']}) in robot.calls
        assert robot.ask('leg', navplan_id=7, visit=robot.last['want']['visit'], last=True)[0]
        robot.nav.update(id=7, status='executing')
        assert until(lambda: robot.last['state'] == 'running')
        robot.anomaly.publish(String(data='not json'))
        robot.anomaly.publish(String(data=json.dumps(
            {'id': 'a1', 'kind': 'fire', 'score': 0.9, 'at': 1.0, 'image': ''})))
        assert until(lambda: (robot.last.get('need') or {}).get('kind') == 'anomaly'), robot.last
        assert until(lambda: 'cancel' in robot.calls)
        assert robot.last['anomalies'][0]['pose']['map'] == 'map1'


def test_a_dead_service_fails_the_skill_and_nothing_hangs(tmp_path):
    with spinning(MissionExecutorNode, lambda: FakeRobot(answers=False),
                  args=params(tmp_path)) as (node, robot):
        start(node, robot, PHOTO)
        assert until(lambda: robot.last['state'] == 'failed'), robot.last
        assert 'not available' in robot.last['message']


def test_a_service_that_never_answers_times_out(tmp_path):
    with spinning(MissionExecutorNode, FakeRobot,
                  args=params(tmp_path, capture_timeout_sec='1.0')) as (node, robot):
        gate = threading.Event()
        robot._capture_real, hung = robot._capture, []

        def hang(req, res):
            hung.append(req)
            gate.wait(8)
            return res
        for s in list(robot.services):
            if s.srv_name.endswith('/capture'):
                s.callback = hang
        start(node, robot, PHOTO)
        ok = until(lambda: robot.last['state'] == 'failed', 6)
        gate.set()
        assert hung and ok and 'no answer' in robot.last['message']


def test_restart_asks_for_help(tmp_path):
    with spinning(MissionExecutorNode, FakeRobot, args=params(tmp_path)) as (node, robot):
        start(node, robot, GOTO)
        assert until(lambda: robot.last.get('want'))
    with spinning(MissionExecutorNode, FakeRobot, args=params(tmp_path)) as (node, robot):
        robot.link.publish(Bool(data=True))
        assert until(lambda: (robot.last.get('need') or {}).get('kind') == 'restart')


def test_says_whether_a_mission_is_open_without_c2(tmp_path):
    with spinning(MissionExecutorNode, FakeRobot, args=params(tmp_path)) as (node, robot):
        assert until(lambda: robot.active == [False])
        start(node, robot, GOTO)
        assert until(lambda: robot.active[-1])
    # Restarted with no link: no report, but the open mission is known
    with spinning(MissionExecutorNode, FakeRobot, args=params(tmp_path)) as (node, robot):
        assert until(lambda: robot.active == [True])
        assert not robot.reports
        robot.link.publish(Bool(data=True))
        ok, message = robot.ask('cancel')
        assert ok, message
        assert until(lambda: robot.active == [True, False])
