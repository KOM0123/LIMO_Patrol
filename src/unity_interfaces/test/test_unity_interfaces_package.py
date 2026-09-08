"""Check installed package metadata."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory


def test_installed_manifest():
    share = Path(get_package_share_directory('unity_interfaces'))
    manifest = ET.parse(share / 'package.xml').getroot()
    assert manifest.findtext('name') == 'unity_interfaces'
    assert manifest.findtext('version') == '0.1.0'
    assert manifest.findtext('export/build_type') == 'ament_cmake'
    assert manifest.findtext('member_of_group') == 'rosidl_interface_packages'
    assert 'rosidl_default_generators' in {
        item.text for item in manifest.findall('buildtool_depend')
    }
    assert 'rosidl_default_runtime' in {
        item.text for item in manifest.findall('exec_depend')
    }
    assert {item.text for item in manifest.findall('depend')} == {
        'builtin_interfaces', 'std_msgs', 'sensor_msgs',
        'geometry_msgs', 'limo_msgs',
    }
