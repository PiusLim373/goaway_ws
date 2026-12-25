"""The stand-in's own API, and va_manager's client reading it."""

import json
import threading
import urllib.error
import urllib.request

import pytest
from va_manager.va_api import VaApi
from va_mock.server import BUILT_IN_JPEG, Incidents, make_server


class Rig:

    def __init__(self):
        self.t = 100.0
        self.incidents = Incidents(clock=lambda: self.t)
        self.server = make_server(self.incidents, port=0)
        self.url = f'http://127.0.0.1:{self.server.server_port}'
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def post(self, path, body):
        req = urllib.request.Request(self.url + path, json.dumps(body).encode(), method='POST')
        with urllib.request.urlopen(req, timeout=2) as r:
            return json.loads(r.read())


@pytest.fixture
def rig():
    r = Rig()
    yield r
    r.server.shutdown()
    r.server.server_close()


def test_trigger_shows_in_status_and_ends_by_itself(rig):
    api = VaApi(rig.url, 2.0)
    assert api.poll() == []
    rig.post('/trigger', {'kind': 'fire', 'sec': 10})
    found = api.poll()
    assert [(d.kind, d.at) for d in found] == [('fire', 100.0)] and 0 < found[0].score <= 1
    rig.t = 109.0
    rig.post('/trigger', {'kind': 'intrusion'})
    assert [d.kind for d in api.poll()] == ['fire', 'intrusion']
    rig.t = 111.0
    assert [d.kind for d in api.poll()] == ['intrusion']


def test_picture_is_the_cameras_latest_or_the_built_in_one(rig):
    api = VaApi(rig.url, 2.0)
    rig.post('/trigger', {'kind': 'fire'})
    assert api.fetch_image(api.poll()[0].image_url) == BUILT_IN_JPEG
    rig.incidents.frame = b'\xff\xd8 camera'
    rig.post('/trigger', {'kind': 'intrusion'})
    rig.incidents.frame = b'later'
    assert api.fetch_image(api.poll()[1].image_url) == b'\xff\xd8 camera'


def test_stop_answering(rig):
    api = VaApi(rig.url, 0.5)
    rig.post('/answering', {'on': False})
    with pytest.raises(OSError):
        api.poll()
    with urllib.request.urlopen(rig.url + '/state', timeout=2) as r:   # the page still works
        assert json.loads(r.read())['answering'] is False
    rig.post('/answering', {'on': True})
    assert api.poll() == []


def test_page_and_bad_requests(rig):
    with urllib.request.urlopen(rig.url + '/', timeout=2) as r:
        assert b'Intrusion' in r.read()
    for path, body in (('/trigger', {'kind': 'flood'}), ('/trigger', {'kind': 'fire', 'sec': -1}),
                       ('/trigger', []), ('/answering', {}), ('/nothing', {})):
        with pytest.raises(urllib.error.HTTPError):
            rig.post(path, body)
    with pytest.raises(OSError):
        VaApi(rig.url, 2.0).fetch_image(rig.url + '/images/99.jpg')
