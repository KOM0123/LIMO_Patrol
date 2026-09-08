"""Check installed package metadata."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory


def test_installed_manifest():
    share = Path(get_package_share_directory('unity_bringup'))
    manifest = ET.parse(share / 'package.xml').getroot()
    assert manifest.findtext('name') == 'unity_bringup'
    assert manifest.findtext('version') == '0.1.0'
    assert manifest.findtext('export/build_type') == 'ament_cmake'
