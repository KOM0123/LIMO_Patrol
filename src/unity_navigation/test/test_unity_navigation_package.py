"""Check installed package metadata and the preserved EKF configuration."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import yaml


def test_installed_manifest():
    share = Path(get_package_share_directory('unity_navigation'))
    manifest = ET.parse(share / 'package.xml').getroot()
    assert manifest.findtext('name') == 'unity_navigation'
    assert manifest.findtext('version') == '0.1.0'
    assert manifest.findtext('export/build_type') == 'ament_python'


def test_installed_ekf_config_matches_source():
    share = Path(get_package_share_directory('unity_navigation'))
    source = Path(__file__).resolve().parents[1] / 'config' / 'limo_ekf.yaml'
    installed = share / 'config' / 'limo_ekf.yaml'
    assert installed.read_bytes() == source.read_bytes()
    config = yaml.safe_load(installed.read_text())['unity_ekf_filter_node']
    params = config['ros__parameters']
    assert params['odom0_differential'] is True
    assert params['odom0_relative'] is False
    assert params['two_d_mode'] is True
