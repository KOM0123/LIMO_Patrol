"""Change the local dashboard account password using hidden terminal input."""
import getpass
import json
import os
import secrets
import sys
import tempfile
from pathlib import Path

from auth import Auth


def change_password(directory, username, password):
    if not password:
        raise ValueError('비밀번호는 비워둘 수 없습니다.')
    directory = Path(directory)
    path = directory / 'credentials.json'
    record = json.loads(path.read_text())
    if 'users' not in record or username not in record['users']:
        raise ValueError(f'존재하지 않는 계정입니다: {username}')
    salt = secrets.token_hex(16)
    record['users'][username].update(salt=salt, hash=Auth.digest(password, salt))
    fd, temporary = tempfile.mkstemp(dir=directory, prefix='.credentials-')
    try:
        with os.fdopen(fd, 'w') as stream:
            json.dump(record, stream)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)
    # The initial password is obsolete; do not leave a plaintext credential behind.
    initial = 'initial-login.txt' if username == 'admin' else f'{username}-initial-login.txt'
    (directory / initial).unlink(missing_ok=True)
    return username


def main():
    if not sys.stdin.isatty():
        print('일반 터미널에서 실행해 주세요. 비밀번호는 화면에 표시되지 않습니다.')
        return 1
    try:
        username = input('변경할 계정 [admin/guest]: ').strip()
        password = getpass.getpass('새 비밀번호: ')
        confirm = getpass.getpass('새 비밀번호 확인: ')
        if password != confirm:
            print('입력한 비밀번호가 다릅니다. 변경하지 않았습니다.')
            return 1
        username = change_password(Path(__file__).resolve().parent / 'config', username, password)
    except (OSError, ValueError) as error:
        print(f'변경 실패: {error}')
        return 1
    except (KeyboardInterrupt, EOFError):
        print('\n변경을 취소했습니다.')
        return 1
    print(f'{username} 계정 비밀번호를 변경했습니다.')
    print('실행 중인 대시보드 서버를 Ctrl+C로 종료한 뒤 start.sh로 다시 실행하세요.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
