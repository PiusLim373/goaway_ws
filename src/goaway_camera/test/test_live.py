"""The newest picture over HTTP."""

import json
import threading
import time
from urllib.error import HTTPError
from urllib.request import urlopen

from goaway_camera.live import Live, make_server
import pytest


@pytest.fixture
def served():
    live = Live('front', wait_sec=0.6, fresh_sec=1.5, keep_sec=1.5)
    server = make_server(live, 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield live, f'http://127.0.0.1:{server.server_address[1]}'
    server.shutdown()
    server.server_close()


def test_serves_the_newest_picture(served):
    live, url = served
    live.put(b'one')
    live.put(b'two')
    with urlopen(f'{url}/front.jpg') as res:
        assert (res.read(), res.headers['Content-Type']) == (b'two', 'image/jpeg')


def test_wanted_only_while_someone_asks(served):
    live, url = served
    assert not live.wanted()
    live.put(b'one')
    urlopen(f'{url}/front.jpg').read()
    assert live.wanted()
    time.sleep(1.6)
    assert not live.wanted()


def test_waits_for_the_first_picture(served):
    live, url = served
    threading.Timer(0.15, live.put, [b'late']).start()
    assert urlopen(f'{url}/front.jpg').read() == b'late'


def test_an_old_picture_is_not_live(served):
    live, url = served
    live.put(b'old')
    time.sleep(1.6)
    with pytest.raises(HTTPError) as err:
        urlopen(f'{url}/front.jpg')
    assert err.value.code == 503
    assert json.loads(err.value.read()) == {'error': 'no frames from front'}


def test_unknown_camera(served):
    live, url = served
    with pytest.raises(HTTPError) as err:
        urlopen(f'{url}/rear.jpg')
    assert err.value.code == 404
    assert not live.wanted()
