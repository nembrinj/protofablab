"""Receive the Grafana measurement command on the processing computer."""

from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Thread


CONTROL_PORT = 8767
START_PATH = '/measurement/start'
GRAFANA_ORIGINS = {'http://localhost:3000', 'http://127.0.0.1:3000'}
# Grafana 11's canvas button adds X-Grafana-Action and X-Grafana-Device-Id to
# every API call, so the browser's CORS preflight asks for them as well.
ALLOWED_HEADERS = 'Content-Type, X-Grafana-Action, X-Grafana-Device-Id, X-Grafana-Org-Id'


class DashboardControl:
    """Run a loopback HTTP server and invoke the thread-safe start signal."""

    def __init__(self, start, port=CONTROL_PORT):
        self._server = ThreadingHTTPServer(
            ('127.0.0.1', port), partial(StartRequest, start))
        self._thread = Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def close(self):
        """Stop listening and close the socket."""
        self._server.shutdown()
        self._server.server_close()
        self._thread.join()


class StartRequest(BaseHTTPRequestHandler):
    timeout = 5

    def __init__(self, start, *args):
        self._start = start
        super().__init__(*args)

    def _valid_request(self):
        if self.path != START_PATH:
            self.send_error(404)
            return False
        port = self.server.server_port
        if self.headers.get('Host') not in {f'127.0.0.1:{port}', f'localhost:{port}'} \
                or self.headers.get('Origin') not in GRAFANA_ORIGINS | {None}:
            self.send_error(403)
            return False
        return True

    def _reply(self, status, content=b''):
        self.send_response(status)
        origin = self.headers.get('Origin')
        if origin in GRAFANA_ORIGINS:
            self.send_header('Access-Control-Allow-Origin', origin)
        self.send_header('Vary', 'Origin')
        self.send_header('Access-Control-Allow-Methods', 'POST')
        self.send_header('Access-Control-Allow-Headers', ALLOWED_HEADERS)
        self.send_header('Access-Control-Max-Age', '600')
        if self.headers.get('Access-Control-Request-Private-Network') == 'true':
            self.send_header('Access-Control-Allow-Private-Network', 'true')
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(content)))
        self.end_headers()
        if content:
            self.wfile.write(content)

    def do_OPTIONS(self):
        """Answer the browser's preflight for the Grafana action."""
        if self._valid_request():
            self._reply(204)

    def do_POST(self):
        """Accept the start signal without touching ROS state on this thread."""
        if not self._valid_request():
            return
        if self.headers.get_content_type() != 'application/json':
            self.send_error(415)
            return
        self._start()
        self._reply(200, b'{"accepted":true}')
