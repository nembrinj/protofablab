"""The Grafana button reaches the start signal through the browser's CORS checks."""

from http.client import HTTPConnection
from threading import Event

import pytest
from walk_session.dashboard_control import DashboardControl, START_PATH


@pytest.fixture
def control():
    started = Event()
    server = DashboardControl(started.set, port=0)
    yield server, started
    server.close()


def request(server, method, headers, body=None):
    port = server._server.server_port
    connection = HTTPConnection('127.0.0.1', port, timeout=5)
    connection.request(method, START_PATH, body=body, headers=headers)
    response = connection.getresponse()
    response.read()
    connection.close()
    return response


def test_preflight_allows_the_headers_grafana_adds(control):
    server, _ = control
    response = request(server, 'OPTIONS', {
        'Origin': 'http://localhost:3000',
        'Access-Control-Request-Method': 'POST',
        'Access-Control-Request-Headers': 'content-type,x-grafana-action,x-grafana-device-id',
    })
    assert response.status == 204
    assert response.getheader('Access-Control-Allow-Origin') == 'http://localhost:3000'
    allowed = {h.strip().lower()
               for h in response.getheader('Access-Control-Allow-Headers').split(',')}
    assert {'content-type', 'x-grafana-action', 'x-grafana-device-id'} <= allowed


def test_post_from_grafana_starts_the_session(control):
    server, started = control
    response = request(server, 'POST', {
        'Origin': 'http://localhost:3000', 'Content-Type': 'application/json',
        'X-Grafana-Action': '1', 'X-Grafana-Device-Id': 'abc',
    }, body='{}')
    assert response.status == 200
    assert started.is_set()


def test_other_origins_are_refused(control):
    server, started = control
    response = request(server, 'POST', {
        'Origin': 'http://example.com', 'Content-Type': 'application/json'}, body='{}')
    assert response.status == 403
    assert not started.is_set()
