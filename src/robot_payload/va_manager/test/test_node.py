"""The node against a VA that answers over HTTP."""

import json
from pathlib import Path
import threading
import time

from fake_va import serve
from htxgrrt_msgs.srv import StringTrigger
import pytest
from rclpy.node import Node
from ros_util import spinning, until
from std_msgs.msg import String
from va_manager.va_manager_node import LATCHED, VaManager

NS = '/test_va_manager'
FIRE = {'kind': 'fire', 'score': 0.8, 'at': 12.5, 'image': '/images/3.jpg'}


class Listener(Node):

    def __init__(self):
        super().__init__('test_va_manager_listener')
        self.got, self.status = [], []
        self.create_subscription(String, f'{NS}/anomaly',
                                 lambda m: self.got.append(json.loads(m.data)), 10)
        self.create_subscription(String, f'{NS}/status',
                                 lambda m: self.status.append(json.loads(m.data)), LATCHED)
        self.cli = self.create_client(StringTrigger, f'{NS}/set')

    def ask(self, data):
        assert self.cli.wait_for_service(10)
        done = threading.Event()
        f = self.cli.call_async(StringTrigger.Request(
            data=data if isinstance(data, str) else json.dumps(data)))
        f.add_done_callback(lambda _f: done.set())
        assert done.wait(10)
        return f.result().success


@pytest.fixture
def rig(tmp_path):
    with serve() as (url, pages, asked):
        params = {'va_url': url, 'poll_sec': 0.1, 'timeout_sec': 1.0, 'clear_sec': 1.0,
                  'incident_dir': tmp_path, 'set_service': f'{NS}/set',
                  'anomaly_topic': f'{NS}/anomaly', 'status_topic': f'{NS}/status'}
        args = [x for k, v in params.items() for x in ('-p', f'{k}:={v}')]
        with spinning(VaManager, Listener, args=args) as (node, listener):
            assert until(lambda: node.count_subscribers(f'{NS}/anomaly') == 1
                         and listener.status)
            yield listener, pages, asked


def test_an_incident_with_its_picture(rig):
    listener, pages, asked = rig
    assert listener.status == [{'on': False, 'detect': []}]
    time.sleep(0.4)
    assert asked == []                                  # off: the VA is left alone
    pages['/status'] = (200, {'anomalies': [FIRE]})
    pages['/images/3.jpg'] = (200, b'jpeg')
    assert listener.ask({'on': True, 'detect': ['fire']})
    assert until(lambda: listener.got)
    a = listener.got[0]
    assert (a['kind'], a['score'], a['at']) == ('fire', 0.8, 12.5) and a['id']
    assert Path(a['image']).read_bytes() == b'jpeg'
    time.sleep(0.5)
    assert len(listener.got) == 1
    assert until(lambda: listener.status[-1] == {'on': True, 'detect': ['fire']})
    pages['/status'] = (200, {'anomalies': []})
    time.sleep(1.6)
    pages['/status'] = (200, {'anomalies': [FIRE]})
    assert until(lambda: len(listener.got) == 2) and listener.got[1]['id'] != a['id']


def test_works_without_the_va_and_without_a_picture(rig):
    listener, pages, asked = rig
    pages['/status'] = (200, b'garbage')
    assert listener.ask({'on': True, 'detect': ['fire', 'intrusion']})
    assert until(lambda: len(asked) > 2)
    pages['/status'] = (200, {'anomalies': [FIRE]})     # its picture is a 404
    assert until(lambda: listener.got) and listener.got[0]['image'] == ''


def test_off_stops_asking(rig):
    listener, pages, asked = rig
    pages['/status'] = (200, {'anomalies': []})
    assert listener.ask({'on': True, 'detect': ['fire']})
    assert until(lambda: asked)
    assert listener.ask({'on': False, 'detect': []})
    time.sleep(0.3)
    n = len(asked)
    time.sleep(0.4)
    assert len(asked) == n


def test_bad_set_is_refused(rig):
    listener, _pages, _asked = rig
    for bad in ('nonsense', '[]', '{}', {'on': 'yes', 'detect': []},
                {'on': True, 'detect': 'fire'}, {'on': True, 'detect': [5]}):
        assert not listener.ask(bad), bad
    assert listener.status == [{'on': False, 'detect': []}]
