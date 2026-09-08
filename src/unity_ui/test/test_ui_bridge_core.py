"""Monitoring and HTTP adapter tests without ROS nodes or listening sockets."""

from io import BytesIO
from unittest.mock import patch

import pytest

from unity_ui.history_api import make_server
from unity_ui.ui_bridge import connection_state


@pytest.mark.parametrize('age,state', [
    (None, 'DISCONNECTED'), (0., 'CONNECTED'), (2., 'DEGRADED'),
    (5., 'DISCONNECTED'), (-1., 'DISCONNECTED'),
])
def test_connection_thresholds(age, state):
    assert connection_state(age, 2., 5.) == state


def test_api_is_loopback_only_and_unknown_image_denied(tmp_path):
    with patch('unity_ui.history_api.HTTPServer') as server:
        make_server(str(tmp_path), 8081)
        address, handler_type = server.call_args.args
    assert address == ('127.0.0.1', 8081)
    handler = object.__new__(handler_type)
    handler.path = '/api/image?path=../../etc/passwd'
    handler.wfile = BytesIO()
    errors = []
    handler.send_error = lambda code, *args: errors.append(code)
    handler.do_GET()
    assert errors == [404]
    assert handler.wfile.getvalue() == b''


def test_mutating_routes_not_implemented(tmp_path):
    with patch('unity_ui.history_api.HTTPServer') as server:
        make_server(str(tmp_path), 8081)
        handler_type = server.call_args.args[1]
    assert not hasattr(handler_type, 'do_POST')
    assert not hasattr(handler_type, 'do_DELETE')
