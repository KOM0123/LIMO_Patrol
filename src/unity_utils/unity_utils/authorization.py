"""관리 서비스는 비공개 토큰 파일이 구성된 경우에만 허용한다."""

import hmac
import os
from pathlib import Path
import stat
from unity_utils.runtime_paths import runtime_root


def token_path():
    return os.environ.get("UNITY_ADMIN_TOKEN_FILE", str(runtime_root() / "admin.token"))


def read_token(path):
    if not path:
        raise ValueError("ADMIN_TOKEN_NOT_CONFIGURED")
    p = Path(path).expanduser()
    if not p.is_absolute() or p.is_symlink():
        raise ValueError("INVALID_ADMIN_TOKEN_PATH")
    info = p.stat()
    if not stat.S_ISREG(info.st_mode) or info.st_mode & 0o077:
        raise ValueError("ADMIN_TOKEN_REQUIRES_PRIVATE_FILE")
    token = p.read_text().strip()
    if len(token) < 32:
        raise ValueError("ADMIN_TOKEN_TOO_SHORT")
    return token


def authorized(path, supplied):
    try:
        return isinstance(supplied, str) and hmac.compare_digest(read_token(path), supplied)
    except (OSError, ValueError, TypeError):
        return False
