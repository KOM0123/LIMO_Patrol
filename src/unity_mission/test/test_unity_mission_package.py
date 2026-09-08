"""Validate imports and installed ROS registration without ROS nodes."""

import importlib
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory


def test_package_import():
    module = importlib.import_module('unity_mission')
    assert module.__version__ == '0.1.0'


def test_installed_manifest():
    share = Path(get_package_share_directory('unity_mission'))
    manifest = ET.parse(share / 'package.xml').getroot()
    assert manifest.findtext('name') == 'unity_mission'
    assert manifest.findtext('version') == '0.1.0'
    assert manifest.findtext('export/build_type') == 'ament_python'
