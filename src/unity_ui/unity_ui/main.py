"""Installed-package entry point for the Unity UI server."""

import runpy
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

IMPLEMENTATION_STATUS = 'implemented_not_build_verified'


def main():
    dashboard_dir = Path(get_package_share_directory('unity_ui')) / 'dashboard'
    server_file = dashboard_dir / 'server.py'
    if not server_file.is_file():
        raise RuntimeError(f'Unity UI server file not found: {server_file}')
    sys.path.insert(0, str(dashboard_dir))
    runpy.run_path(str(server_file), run_name='__main__')


if __name__ == '__main__':
    main()
