"""설치된 후면 화면을 실행한다."""

import runpy
from pathlib import Path
from ament_index_python.packages import get_package_share_directory


def main():
    root = Path(get_package_share_directory("unity_display_ui")) / "dashboard"
    runpy.run_path(str(root / "server.py"), run_name="__main__")
