"""권한과 실행 경로의 회귀 검증."""

from unity_utils.authorization import authorized, token_path
from unity_utils.web_auth import Auth


def test_tokens_require_private_file_and_exact_value(tmp_path):
    path = tmp_path / "token"
    token = "test-secret-" * 4
    path.write_text(token)
    path.chmod(0o600)
    assert authorized(path, token)
    assert not authorized(path, token + "x")
    assert not authorized(path, None)
    assert not authorized(path, "잘못된 토큰")
    path.chmod(0o644)
    assert not authorized(path, token)
    path.chmod(0o600)
    link = tmp_path / "link"
    link.symlink_to(path)
    assert not authorized(link, token)


def test_runtime_path_is_shared_by_token_and_credentials(tmp_path, monkeypatch):
    monkeypatch.delenv("UNITY_ADMIN_TOKEN_FILE", raising=False)
    monkeypatch.setenv("UNITY_RUNTIME_DIR", str(tmp_path))
    assert token_path() == str(tmp_path / "admin.token")
    first = Auth()
    second = Auth(cookie_name="limo_rear_session")
    assert first.record == second.record
    password = (tmp_path / "ui/config/initial-login.txt").read_text().split("Password: ")[1].strip()
    token, status = second.login("admin", password, "local")
    assert status == 200
    assert second.can_control({"Cookie": "limo_rear_session=" + token})
    assert not second.can_control({"Cookie": "limo_session=" + token})
    assert first.path.stat().st_mode & 0o077 == 0


def test_guest_cannot_control(tmp_path):
    auth = Auth(tmp_path)
    password = (tmp_path / "guest-initial-login.txt").read_text().split("Password: ")[1].strip()
    token, code = auth.login("guest", password, "local")
    assert code == 200
    headers = {"Cookie": "limo_session=" + token}
    assert auth.valid(headers) and not auth.can_control(headers)
