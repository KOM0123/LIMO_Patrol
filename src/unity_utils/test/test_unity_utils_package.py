"""Validate imports and installed ROS registration without ROS nodes."""

import importlib
import xml.etree.ElementTree as ET
from importlib.metadata import distribution
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

import pytest

import yaml


def test_package_import():
    """The installed package exposes its declared version."""
    module = importlib.import_module('unity_utils')
    assert module.__version__ == '0.1.0'


def test_installed_manifest():
    """The installed manifest identifies an ament Python package."""
    share = Path(get_package_share_directory('unity_utils'))
    manifest = ET.parse(share / 'package.xml').getroot()
    assert manifest.findtext('name') == 'unity_utils'
    assert manifest.findtext('version') == '0.1.0'
    assert manifest.findtext('export/build_type') == 'ament_python'


@pytest.mark.parametrize('name', [
    'unity_limo_status_adapter', 'unity_startup_monitor',
])
def test_entrypoints_load_without_starting_a_node(name):
    """Both utility executables are importable without ROS side effects."""
    entries = [
        entry for entry in distribution('unity_utils').entry_points
        if entry.group == 'console_scripts'
        and entry.name == name
    ]
    assert len(entries) == 1
    assert callable(entries[0].load())


def test_installed_adapter_config_and_runtime_dependencies():
    """Installed config and declared runtime packages match source."""
    share = Path(get_package_share_directory('unity_utils'))
    installed = share / 'config' / 'limo_status_adapter.yaml'
    source = Path(__file__).resolve().parents[1] / 'config' / installed.name
    assert installed.read_bytes() == source.read_bytes()
    parameters = yaml.safe_load(installed.read_text())[
        'unity_limo_status_adapter']['ros__parameters']
    assert parameters == {
        'stale_timeout_sec': 1.5, 'publish_rate_hz': 10.0,
    }
    manifest = ET.parse(share / 'package.xml').getroot()
    assert {item.text for item in manifest.findall('exec_depend')} == {
        'rclpy', 'rcl_interfaces', 'builtin_interfaces',
        'limo_msgs', 'unity_interfaces', 'lifecycle_msgs', 'nav2_msgs',
        'nav_msgs', 'sensor_msgs', 'tf2_ros',
    }
