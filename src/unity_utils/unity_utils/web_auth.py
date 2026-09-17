import fcntl
import os
import hashlib
import hmac
import json
import secrets
import threading
import time
from pathlib import Path
from unity_utils.runtime_paths import runtime_root
from http.cookies import SimpleCookie


class Auth:
    def __init__(self, directory=None, cookie_name="limo_session"):
        self.cookie_name = cookie_name

        directory = Path(directory or runtime_root() / "ui" / "config")
        directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        # 두 화면이 동시에 시작해도 계정 파일을 덮어쓰지 않는다.
        with (directory / ".credentials.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            self.path = directory / "credentials.json"
            if not self.path.exists():
                password = secrets.token_urlsafe(12)
                salt = secrets.token_hex(16)
                record = {
                    "users": {
                        "admin": {
                            "role": "admin",
                            "salt": salt,
                            "hash": self.digest(password, salt),
                        }
                    }
                }
                with self.path.open("x") as f:
                    self.path.chmod(0o600)
                    json.dump(record, f)
                initial = directory / "initial-login.txt"
                with initial.open("w") as f:
                    initial.chmod(0o600)
                    f.write(f"Username: admin\nPassword: {password}\n")
            self.record = json.loads(self.path.read_text())

            if "users" not in self.record:
                legacy = self.record
                self.record = {
                    "users": {
                        legacy.get("username", "admin"): {
                            "role": "admin",
                            "salt": legacy["salt"],
                            "hash": legacy["hash"],
                        }
                    }
                }

            if "gest" in self.record["users"] and "guest" not in self.record["users"]:
                self.record["users"]["guest"] = self.record["users"].pop("gest")
                old_initial = directory / "gest-initial-login.txt"
                new_initial = directory / "guest-initial-login.txt"
                if old_initial.exists():
                    old_initial.replace(new_initial)
                    new_initial.chmod(0o600)
            if "guest" not in self.record["users"]:
                password = secrets.token_urlsafe(12)
                salt = secrets.token_hex(16)
                self.record["users"]["guest"] = {
                    "role": "viewer",
                    "salt": salt,
                    "hash": self.digest(password, salt),
                }
                initial = directory / "guest-initial-login.txt"
                with initial.open("w") as f:
                    initial.chmod(0o600)
                    f.write(f"Username: guest\nPassword: {password}\n")
            temporary = directory / "credentials.tmp"
            descriptor = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
            with os.fdopen(descriptor, "w") as stream:
                json.dump(self.record, stream)
                stream.flush()
                os.fsync(stream.fileno())
            temporary.replace(self.path)
            self.path.chmod(0o600)
        self.sessions = {}
        self.failures = {}
        self.lock = threading.Lock()

    @staticmethod
    def digest(password, salt):
        return hashlib.pbkdf2_hmac("sha256", password.encode(), bytes.fromhex(salt), 250000).hex()

    def login(self, username, password, ip):
        now = time.monotonic()
        with self.lock:
            self.failures = {k: v for k, v in self.failures.items() if now - v[1] < 60}
            count, _ = self.failures.get(ip, (0, now))
            if count >= 5:
                return None, 429
            user = self.record["users"].get(username)
            valid = bool(user) and hmac.compare_digest(
                self.digest(password, user["salt"]), user["hash"]
            )
            if not valid:
                self.failures[ip] = (count + 1, now)
                return None, 401
            self.failures.pop(ip, None)
            self.sessions = {k: v for k, v in self.sessions.items() if v["expires"] > now}
            token = secrets.token_urlsafe(32)
            self.sessions[token] = {
                "expires": now + 28800,
                "username": username,
                "role": user["role"],
            }
            return token, 200

    def token(self, headers):
        try:
            cookie = SimpleCookie(headers.get("Cookie", ""))
            return cookie[self.cookie_name].value if self.cookie_name in cookie else ""
        except Exception:
            return ""

    def valid(self, headers):
        with self.lock:
            session = self.sessions.get(self.token(headers))
            return bool(session and session["expires"] > time.monotonic())

    def session(self, headers):
        with self.lock:
            session = self.sessions.get(self.token(headers))
            if not session or session["expires"] <= time.monotonic():
                return None
            return dict(session)

    def can_control(self, headers):
        session = self.session(headers)
        return bool(session and session["role"] == "admin")

    def logout(self, headers):
        with self.lock:
            self.sessions.pop(self.token(headers), None)
