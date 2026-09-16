"""Ensure local dashboard credentials never become package data."""

import runpy
from pathlib import Path

import setuptools


def test_dashboard_package_excludes_local_credentials(monkeypatch):
    captured = {}
    monkeypatch.setattr(setuptools, 'setup', lambda **kwargs: captured.update(kwargs))
    package_root = Path(__file__).parents[1]
    runpy.run_path(str(package_root / 'setup.py'), run_name='unity_ui_setup_test')
    packaged = {
        Path(item).as_posix()
        for _destination, items in captured['data_files']
        for item in items
    }
    assert 'config/credentials.json' not in packaged
    assert not any(path.endswith('initial-login.txt') for path in packaged)
