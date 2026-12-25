from fake_va import serve
import pytest
from va_manager.va_api import Detection, VaApi


def test_poll():
    with serve() as (url, pages, _asked):
        pages['/status'] = (200, {'anomalies': [
            {'kind': 'fire', 'score': 0.8, 'at': 12.5, 'image': '/images/3.jpg'},
            {'kind': 'intrusion'}, {'score': 1}, 'junk', {'kind': 5}]})
        assert VaApi(url + '/', 2.0).poll() == [
            Detection('fire', 0.8, 12.5, f'{url}/images/3.jpg'),
            Detection('intrusion', None, None, '')]


@pytest.mark.parametrize('page', [
    (500, {}), (404, {}), (200, b'not json'), (200, []), (200, {'anomalies': 'none'}), (200, {})])
def test_bad_answers_are_no_answer(page):
    with serve() as (url, pages, _asked):
        pages['/status'] = page
        with pytest.raises((OSError, ValueError)):
            VaApi(url, 2.0).poll()


def test_nobody_there():
    with pytest.raises(OSError):
        VaApi('http://127.0.0.1:9', 0.5).poll()


def test_fetch_image():
    with serve() as (url, pages, _asked):
        pages['/images/3.jpg'] = (200, b'jpeg')
        api = VaApi(url, 2.0)
        assert api.fetch_image(f'{url}/images/3.jpg') == b'jpeg'
        with pytest.raises(OSError):
            api.fetch_image(f'{url}/images/4.jpg')
        pages['/images/5.jpg'] = (200, b'')
        with pytest.raises(ValueError):
            api.fetch_image(f'{url}/images/5.jpg')
        with pytest.raises(ValueError):
            api.fetch_image('file:///etc/hostname')
