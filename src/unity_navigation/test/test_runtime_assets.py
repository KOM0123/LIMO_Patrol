"""Validate the self-contained LIMO navigation runtime assets."""

from pathlib import Path
from types import SimpleNamespace

from PIL import Image
import yaml

from unity_navigation.waypoint_recorder import (
    WaypointRecorder, empty_catalog, quaternion_to_yaw)


ROOT = Path(__file__).parents[1]
MAP_DIR = ROOT / 'maps' / 'mapping_20260914'


def test_map_assets_are_self_contained_and_match_revision_2():
    metadata = yaml.safe_load((MAP_DIR / 'Mapping.yaml').read_text())
    assert metadata['image'] == 'Mapping.pgm'
    assert metadata['resolution'] == 0.05
    assert metadata['origin'] == [-13.7796, -22.9705, 0.0]
    assert Image.open(MAP_DIR / 'Mapping.pgm').size == (516, 746)
    with (MAP_DIR / 'Mapping.pcd').open('rb') as handle:
        assert handle.readline() == b'# .PCD v0.7 - Point Cloud Data file format\n'


def test_launch_defaults_resolve_project_assets_not_home_directories():
    source = (ROOT / 'launch' / 'limo_navigation.launch.py').read_text()
    assert "get_package_share_directory('unity_navigation')" in source
    assert 'diff_navigation_params.filled.yaml' in source
    assert "'Mapping.yaml'" in source
    assert "'Mapping.pcd'" in source
    assert '/home/' not in source
    assert '~/Mapping' not in source
    assert '~/3D_Mapping' not in source


def test_waypoint_recorder_helpers_emit_project_schema():
    catalog = empty_catalog('map-a', '2')
    assert catalog['kind'] == 'waypoint_template'
    assert catalog['map_id'] == 'map-a'
    assert catalog['map_version'] == '2'
    assert catalog['waypoints'] == {}
    assert quaternion_to_yaw(0.0, 0.0, 0.0, 1.0) == 0.0


def test_waypoint_recorder_rejects_duplicate_name():
    fake = SimpleNamespace(
        catalog={'waypoints': {'강의실2': {}}}, latest_pose=object())
    try:
        WaypointRecorder.save_current_pose(fake, '강의실2')
    except ValueError as exc:
        assert str(exc) == 'duplicate waypoint name: 강의실2'
    else:
        raise AssertionError('duplicate waypoint name was accepted')
