"""Local operator credentials and expiring in-memory sessions."""
import hashlib
import hmac
import json
import secrets
import threading
import time
from pathlib import Path
from http.cookies import SimpleCookie


class Auth:
    def __init__(self, directory=None):
        # Keep credentials with the dashboard so the complete directory can be
        # moved to another computer without silently creating different users.
        directory = Path(directory or Path(__file__).resolve().parent / 'config')
        directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.path = directory / 'credentials.json'
        if not self.path.exists():
            password = secrets.token_urlsafe(12)
            salt = secrets.token_hex(16)
            record = {'users': {'admin': {'role': 'admin', 'salt': salt,
                      'hash': self.digest(password, salt)}}}
            with self.path.open('x') as f:
                self.path.chmod(0o600)
                json.dump(record, f)
            initial = directory / 'initial-login.txt'
            with initial.open('w') as f:
                initial.chmod(0o600)
                f.write(f'Username: admin\nPassword: {password}\n')
        self.record = json.loads(self.path.read_text())
        # Migrate the original single-admin credential format without changing
        # the existing administrator password.
        if 'users' not in self.record:
            legacy = self.record
            self.record = {'users': {
                legacy.get('username', 'admin'): {
                    'role': 'admin',
                    'salt': legacy['salt'],
                    'hash': legacy['hash'],
                }
            }}
        # Correct the original misspelled viewer account while preserving its
        # password hash and role.
        if 'gest' in self.record['users'] and 'guest' not in self.record['users']:
            self.record['users']['guest'] = self.record['users'].pop('gest')
            old_initial = directory / 'gest-initial-login.txt'
            new_initial = directory / 'guest-initial-login.txt'
            if old_initial.exists():
                old_initial.replace(new_initial)
                new_initial.chmod(0o600)
        if 'guest' not in self.record['users']:
            password = secrets.token_urlsafe(12)
            salt = secrets.token_hex(16)
            self.record['users']['guest'] = {
                'role': 'viewer',
                'salt': salt,
                'hash': self.digest(password, salt),
            }
            initial = directory / 'guest-initial-login.txt'
            with initial.open('w') as f:
                initial.chmod(0o600)
                f.write(f'Username: guest\nPassword: {password}\n')
        self.path.write_text(json.dumps(self.record))
        self.path.chmod(0o600)
        self.sessions = {}
        self.failures = {}
        self.lock = threading.Lock()

    @staticmethod
    def digest(password, salt):
        return hashlib.pbkdf2_hmac('sha256', password.encode(), bytes.fromhex(salt), 250000).hex()

    def login(self, username, password, ip):
        now = time.monotonic()
        with self.lock:
            self.failures = {k: v for k, v in self.failures.items() if now - v[1] < 60}
            count, _ = self.failures.get(ip, (0, now))
            if count >= 5:
                return None, 429
            user = self.record['users'].get(username)
            valid = bool(user) and hmac.compare_digest(
                self.digest(password, user['salt']), user['hash'])
            if not valid:
                self.failures[ip] = (count + 1, now)
                return None, 401
            self.failures.pop(ip, None)
            self.sessions = {
                k: v for k, v in self.sessions.items()
                if v['expires'] > now
            }
            token = secrets.token_urlsafe(32)
            self.sessions[token] = {
                'expires': now + 28800,
                'username': username,
                'role': user['role'],
            }
            return token, 200

    def token(self, headers):
        try:
            cookie = SimpleCookie(headers.get('Cookie', ''))
            return cookie['limo_session'].value if 'limo_session' in cookie else ''
        except Exception:
            return ''

    def valid(self, headers):
        with self.lock:
            session = self.sessions.get(self.token(headers))
            return bool(session and session['expires'] > time.monotonic())

    def session(self, headers):
        with self.lock:
            session = self.sessions.get(self.token(headers))
            if not session or session['expires'] <= time.monotonic():
                return None
            return dict(session)

    def can_control(self, headers):
        session = self.session(headers)
        return bool(session and session['role'] == 'admin')

    def logout(self, headers):
        with self.lock:
            self.sessions.pop(self.token(headers), None)
