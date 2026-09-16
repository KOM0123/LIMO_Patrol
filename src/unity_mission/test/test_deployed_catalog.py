"""Validate the real map catalog without launching ROS nodes."""

from pathlib import Path

import yaml

from unity_mission.mission_core import load_catalog


ROOT = Path(__file__).parents[2]
WAYPOINT_FILE = (
    ROOT / 'unity_navigation' / 'waypoints' / 'waypoints.filled.yaml')
TRAJECTORY_FILE = (
    ROOT / 'unity_navigation' / 'trajectories' / 'trajectories.filled.yaml')
TRAJECTORIES = {'전체순찰', '내부순찰', '외부순찰'}


def _load_deployed_catalog():
    return load_catalog(
        yaml.safe_load(WAYPOINT_FILE.read_text(encoding='utf-8')),
        yaml.safe_load(TRAJECTORY_FILE.read_text(encoding='utf-8')))


def test_deployed_catalog_has_indoor_and_outdoor_patrols():
    catalog = _load_deployed_catalog()
    assert set(catalog.trajectories) == TRAJECTORIES
    assert len(catalog.waypoints) == 43
    assert len(catalog.trajectories['내부순찰']) == 17
    assert len(catalog.trajectories['외부순찰']) == 27


def test_indoor_is_classroom_2_and_outdoor_is_everything_else():
    catalog = _load_deployed_catalog()
    indoor = catalog.trajectories['내부순찰']
    outdoor = catalog.trajectories['외부순찰']
    assert indoor[0] == indoor[-1] == '강의실2'
    assert set(indoor) == {
        waypoint for waypoint in catalog.waypoints
        if waypoint.startswith('강의실2')}
    assert outdoor == list(
        waypoint for waypoint in catalog.waypoints
        if not waypoint.startswith('강의실2'))
    assert set(indoor) | set(outdoor) == set(catalog.waypoints)
    assert set(indoor).isdisjoint(outdoor)
