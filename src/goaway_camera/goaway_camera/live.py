"""The newest picture over HTTP, for the C2's live view: GET /<camera>.jpg."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import time


class Live:

    def __init__(self, name, wait_sec=2.7, fresh_sec=1.0, keep_sec=5.0):
        """
        Set the times: wait_sec for a picture, fresh_sec until it is old, keep_sec of interest.

        The C2 gives up after 3 s.
        """
        self.name = name
        self._wait, self._fresh, self._keep = wait_sec, fresh_sec, keep_sec
        self._new = threading.Condition()
        self._jpeg, self._at = None, 0.0
        self._asked = None

    def put(self, jpeg):
        with self._new:
            self._jpeg, self._at = jpeg, time.monotonic()
            self._new.notify_all()

    def wanted(self):
        """Tell whether someone asked lately."""
        asked = self._asked
        return asked is not None and time.monotonic() - asked < self._keep

    def _is_fresh(self):
        return self._jpeg is not None and time.monotonic() - self._at < self._fresh

    def get(self):
        """Return the newest picture; waits for one while the camera starts. None: no picture."""
        self._asked = time.monotonic()
        with self._new:
            return self._jpeg if self._new.wait_for(self._is_fresh, self._wait) else None


def make_server(live, port):
    """Serve this machine only: goaway_ui's backend passes it on."""

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        timeout = 30

        def do_GET(self):  # noqa: N802
            if self.path != f'/{live.name}.jpg':
                self._error(404, 'this robot has no such camera')
                return
            jpeg = live.get()
            if jpeg is None:
                self._error(503, f'no frames from {live.name}')
            else:
                self._send(200, 'image/jpeg', jpeg)

        def _error(self, code, text):
            self._send(code, 'application/json', json.dumps({'error': text}).encode())

        def _send(self, code, kind, body):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            try:
                self.wfile.write(body)
            except ConnectionError:
                self.close_connection = True

        def log_message(self, *_args):
            pass

    server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
    server.daemon_threads = True
    return server
