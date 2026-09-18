"""읽기 전용 설치 디렉터리와 분리된 사용자 실행 데이터 경로."""

import os
from pathlib import Path


def runtime_root():
    return Path(
        os.environ.get("UNITY_RUNTIME_DIR", str(Path.home() / ".local/state/unity"))
    ).expanduser()
