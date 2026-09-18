"""두 화면의 실제 HTTP 인증·제어 경계를 로컬 테스트 서버로 검증한다."""

from functools import partial
from http.server import ThreadingHTTPServer
import http.client
import importlib.util
import json
from pathlib import Path
import threading
from types import SimpleNamespace

import pytest
from unity_utils.web_auth import Auth


@pytest.fixture(params=["unity_ui", "unity_display_ui"])
def http_server(request, tmp_path):
    root = Path(__file__).resolve().parents[2] / request.param
    spec = importlib.util.spec_from_file_location(
        "control_http_" + request.param, root / "server.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    cookie = "limo_session" if request.param == "unity_ui" else "limo_rear_session"
    module.auth = Auth(tmp_path, cookie_name=cookie)
    calls = []
    module.drive = SimpleNamespace(set_manual_enabled=lambda _: None)
    module.control = SimpleNamespace(
        emergency=lambda activate, ack: (
            calls.append((activate, ack)),
            {"accepted": True, "state": "ESTOP_LATCHED"},
        )[1]
    )
    module.telemetry = SimpleNamespace(
        emergency_stop=lambda: (
            calls.append((True, False)),
            {"stop_requested": True, "state": "ESTOP_LATCHED"},
        )[1]
    )
    module.log_database = SimpleNamespace(
        append=lambda level, message: {"level": level, "message": message}
    )
    server = ThreadingHTTPServer(
        ("127.0.0.1", 0), partial(module.Handler, directory=str(root / "web"))
    )
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()

    def send(path, data, cookie_header=None, origin=None):
        connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=3.0)
        headers = {"Content-Type": "application/json"}
        if cookie_header:
            headers["Cookie"] = cookie_header
        if origin:
            headers["Origin"] = origin
        connection.request("POST", path, json.dumps(data), headers)
        response = connection.getresponse()
        result = response.status, dict(response.getheaders()), response.read()
        connection.close()
        return result

    yield request.param, tmp_path, send, calls
    server.shutdown()
    server.server_close()
    thread.join(timeout=2.0)


def test_control_requires_admin_session_and_rejects_cross_origin(http_server):
    name, root, send, calls = http_server
    endpoint = "/api/safety/estop" if name == "unity_ui" else "/api/emergency"
    assert send(endpoint, {"activate": True})[0] in (401, 403)
    assert not calls
    password = (root / "initial-login.txt").read_text().split("Password: ")[1].strip()
    status, headers, _ = send("/api/login", {"username": "admin", "password": password})
    assert status == 200
    cookie = headers["Set-Cookie"].split(";")[0]
    assert send(endpoint, {"activate": True}, cookie, "https://untrusted.invalid")[0] == 403
    assert not calls
    assert send(endpoint, {"activate": True}, cookie)[0] == 200
    assert calls == [(True, False)]
    assert send(endpoint, [], cookie)[0] in (400, 409)


def test_rear_camera_enable_does_not_depend_on_removed_browser_flag():
    root = Path(__file__).resolve().parents[2] / "unity_display_ui"
    spec = importlib.util.spec_from_file_location("rear_camera_regression", root / "server.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    requests = []
    future = SimpleNamespace(done=lambda: True, result=lambda: SimpleNamespace(success=True))
    node = SimpleNamespace(
        camera_client=SimpleNamespace(
            wait_for_service=lambda **kw: True,
            call_async=lambda request: (requests.append(request), future)[1],
        )
    )
    assert module.RearTelemetry.set_camera(node, True)
    assert requests[0].data is True


def test_rear_start_requires_configured_route_and_return_uses_mission_service(monkeypatch):
    root = Path(__file__).resolve().parents[2] / "unity_display_ui"
    spec = importlib.util.spec_from_file_location("rear_mission_regression", root / "server.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    calls = []
    node = SimpleNamespace(
        mission=lambda command, **kwargs: (
            calls.append((command, kwargs)),
            SimpleNamespace(current_state="PATROLLING", result_code="OK"),
        )[1]
    )
    monkeypatch.setattr(module.ControlClient, "status", lambda _: {"blocked": False})
    monkeypatch.delenv("REAR_DEFAULT_TRAJECTORY", raising=False)
    with pytest.raises(RuntimeError):
        module.RearTelemetry.request_mission(node, "START")
    assert not calls
    monkeypatch.setenv("REAR_DEFAULT_TRAJECTORY", "route_a")
    assert module.RearTelemetry.request_mission(node, "START")["ok"]
    assert calls[-1] == ("START", {"trajectory_id": "route_a"})
    module.RearTelemetry.request_mission(node, "RETURN")
    assert calls[-1] == ("RETURN", {"trajectory_id": ""})
    monkeypatch.setattr(module.ControlClient, "status", lambda _: {"blocked": True})
    with pytest.raises(RuntimeError):
        module.RearTelemetry.request_mission(node, "RETURN")
