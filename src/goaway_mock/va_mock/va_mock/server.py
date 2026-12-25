"""
The stand-in video analytics over HTTP: a page with buttons instead of detection. No ROS here.

    GET  /status           {"anomalies": [{"kind", "score", "at", "image"}]}: what is wrong now
    GET  /images/<n>.jpg   the picture of an incident
    GET  /                 the page; GET /state: what it shows
    POST /trigger          {"kind": "intrusion" or "fire", "sec": 10}
    POST /answering        {"on": false}: /status and /images stop answering, as if the VA died

This API is made up: only this package and va_manager/va_api.py know it.
"""

import base64
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib import resources
import json
import threading
import time

KINDS = ('intrusion', 'fire')
TRIGGER_SEC = 10.0
IMAGES_KEPT = 20
MAX_BODY = 10000

BUILT_IN_JPEG = base64.b64decode(
    '/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAoHBwgHBgoICAgLCgoLDhgQDg0NDh0VFhEYIx8lJCIfIiEmKzcvJik0'
    'KSEiMEExNDk7Pj4+JS5ESUM8SDc9Pjv/2wBDAQoLCw4NDhwQEBw7KCIoOzs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7'
    'Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozv/wAARCAB4AKADASIAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAA'
    'AAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAk'
    'M2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKT'
    'lJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QA'
    'HwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdh'
    'cRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hp'
    'anN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk'
    '5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwDzmiiuwsbHw9Z+E7PVNUsJZ3mkaMmJ2yTubHG4DotehGPMc05q'
    'CRx9FdV/aHgf/oDXv/fZ/wDjlH9oeB/+gNe/99n/AOOU+TzRPtX/ACs5Wiuq/tDwP/0Br3/vs/8Axyj+0PA//QGv'
    'f++z/wDHKOTzQe1f8rOVorqv7Q8D/wDQGvf++z/8co/tDwP/ANAa9/77P/xyjk80HtX/ACs5Wiuq/tDwP/0Br3/v'
    's/8Axyj+0PA//QGvf++z/wDHKOTzQe1f8rOVorqv7Q8D/wDQGvf++z/8co/tDwP/ANAa9/77P/xyjk80HtX/ACs5'
    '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')


class Incidents:
    """What the buttons set off, each for some seconds."""

    def __init__(self, clock=time.time):
        self._clock = clock
        self._lock = threading.Lock()
        self._n = 0
        self._list = []             # [{n, kind, at, until}]
        self._images = OrderedDict()
        self.frame = None           # the camera's latest JPEG
        self.answering = True
        self.asked_at = None

    def trigger(self, kind, sec):
        with self._lock:
            now = self._clock()
            self._n += 1
            self._images[self._n] = self.frame or BUILT_IN_JPEG
            while len(self._images) > IMAGES_KEPT:
                self._images.popitem(last=False)
            self._list.append({'n': self._n, 'kind': kind, 'at': now, 'until': now + sec})

    def active(self):
        with self._lock:
            now = self._clock()
            self._list = [i for i in self._list if i['until'] > now]
            return [{'kind': i['kind'], 'score': 0.9, 'at': i['at'],
                     'image': f'/images/{i["n"]}.jpg'} for i in self._list]

    def image(self, n):
        with self._lock:
            return self._images.get(n)

    def asked(self):
        self.asked_at = self._clock()

    def state(self):
        ago = None if self.asked_at is None else round(self._clock() - self.asked_at, 1)
        return {'answering': self.answering, 'anomalies': self.active(), 'asked_ago': ago,
                'camera': self.frame is not None}


class Handler(BaseHTTPRequestHandler):
    incidents = None        # set by make_server

    def log_message(self, *_args):
        pass

    def _send(self, body, kind='application/json', status=200):
        raw = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(status)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def _refuse(self, why, status=400):
        self._send({'error': why}, status=status)

    def do_GET(self):  # noqa: N802
        inc = self.incidents
        if self.path == '/':
            page = resources.files('va_mock').joinpath('static/index.html').read_bytes()
            self._send(page, 'text/html; charset=utf-8')
        elif self.path == '/state':
            self._send(inc.state())
        elif self.path == '/status':
            if inc.answering:
                inc.asked()
                self._send({'anomalies': inc.active()})
        elif self.path.startswith('/images/') and self.path.endswith('.jpg'):
            n = self.path[len('/images/'):-len('.jpg')]
            data = inc.image(int(n)) if n.isdecimal() else None
            if data is None:
                self._refuse('no such image', 404)
            elif inc.answering:
                self._send(data, 'image/jpeg')
        else:
            self._refuse('not found', 404)

    def do_POST(self):  # noqa: N802
        try:
            length = int(self.headers.get('Content-Length') or 0)
            body = json.loads(self.rfile.read(min(length, MAX_BODY)) or b'{}')
            if not isinstance(body, dict):
                raise ValueError('want a JSON object')
            if self.path == '/trigger':
                kind, sec = body.get('kind'), body.get('sec', TRIGGER_SEC)
                if kind not in KINDS:
                    raise ValueError(f'kind must be one of {KINDS}')
                if isinstance(sec, bool) or not isinstance(sec, (int, float)) \
                        or not 0 < sec <= 3600:
                    raise ValueError('sec must be between 0 and 3600')
                self.incidents.trigger(kind, float(sec))
            elif self.path == '/answering':
                if not isinstance(body.get('on'), bool):
                    raise ValueError('on must be true or false')
                self.incidents.answering = body['on']
            else:
                self._refuse('not found', 404)
                return
        except ValueError as exc:
            self._refuse(str(exc))
            return
        self._send(self.incidents.state())


def make_server(incidents, port, host='0.0.0.0'):
    handler = type('BoundHandler', (Handler,), {'incidents': incidents})
    return ThreadingHTTPServer((host, port), handler)
