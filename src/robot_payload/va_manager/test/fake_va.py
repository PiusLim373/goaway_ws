"""An HTTP server that answers what a test tells it to."""

from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading


@contextmanager
def serve():
    """Yield (url, pages); pages: {path: (status, bytes or JSON-able)}. Others: 404."""
    pages, asked = {}, []

    class Handler(BaseHTTPRequestHandler):

        def do_GET(self):  # noqa: N802
            asked.append(self.path)
            status, body = pages.get(self.path, (404, b''))
            raw = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(status)
            self.send_header('Content-Length', str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def log_message(self, *_args):
            pass

    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        yield f'http://127.0.0.1:{server.server_port}', pages, asked
    finally:
        server.shutdown()
        server.server_close()
