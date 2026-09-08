"""Check installed planning templates without creating deployment paths."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml


def read_template(package, relative):
    path = Path(get_package_share_directory(package)) / relative
    return yaml.safe_load(path.read_text())


def test_deployment_template_does_not_claim_operational_readiness():
    config = read_template('unity_bringup', 'config/deployment.template.yaml')
    assert config['kind'] == 'deployment_template_not_ros_parameters'
    assert config['runtime_enabled'] is False
    assert all(value is None for value in config['limo'].values())
    assert config['admin']['cache_root'] is None
    assert not config['admin']['required_for_robot_readiness']
    assert config['platform']['ros_domain_id'] == 0
    assert config['platform']['motion_mode'] == 'four_differential'
    assert 'database' not in config['runtime_layout']
    assert config['runtime_layout']['event_log'] == 'logs/events.jsonl'
    assert not config['retention']['automatic_delete']
    assert all(value is None for value in config['storage_limits'].values())
    assert not config['backup']['include_credentials']


def test_provided_parameter_files_are_real_and_not_planning_templates():
    config = read_template('unity_bringup', 'config/deployment.template.yaml')
    for reference in config['provided_ros_parameter_files']:
        value = read_template(reference['package'], reference['path'])
        assert not reference['path'].endswith('.template.yaml')
        assert 'kind' not in value


@pytest.mark.parametrize('relative,items', [
    ('maps/map_catalog.template.yaml', 'maps'),
    ('waypoints/waypoints.template.yaml', 'waypoints'),
    ('trajectories/trajectories.template.yaml', 'trajectories'),
])
def test_navigation_templates_have_no_invented_coordinates(relative, items):
    config = read_template('unity_navigation', relative)
    assert not config['runtime_enabled']
    assert config['frame_id'] == 'map'
    assert not config[items]
    if items != 'maps':
        assert config['map_id'] is None
        assert config['map_version'] is None
    else:
        assert config['selected_map_id'] is None


def test_model_catalog_leaves_artifacts_and_preprocessing_unset():
    config = read_template(
        'unity_vision', 'models/model_catalog.template.yaml')
    assert not config['runtime_enabled']
    assert config['class_to_scenario_mapping'] is None
    assert {model['role'] for model in config['models']} == {
        'detector', 'liquid_segmenter',
    }
    for model in config['models']:
        assert all(value is None for key, value in model.items()
                   if key != 'role')
